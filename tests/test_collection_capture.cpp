#include "hand_eye_gui/CollectionCapture.hpp"
#include "hand_eye_gui/CollectionPoseRecord.hpp"
#include "utils/collection_undistortion.hpp"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QTemporaryDir>
#include <chrono>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

namespace {
void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
QJsonObject record(const QString& path) {
    QFile file(path); require(file.open(QIODevice::ReadOnly), "pose record missing");
    return QJsonDocument::fromJson(file.readAll()).object();
}
QString jsonPath(const QString& image) { return image.left(image.size() - 4) + ".json"; }
class Camera : public AICamera {
public:
    Camera() : AICamera(CameraConfig{}) {}
    int acquisitions = 0;
    bool incomplete = false;
    std::function<void()> acquiring;
    bool open() override { return true; }
    void close() override {}
    bool isOpened() const override { return true; }
    cv::Mat captureOneFrame(int) override { return {}; }
    bool setColorExposureTime(int) override { return true; }
    int getColorExposureTime() override { return 5000; }
    bool setAutoExposure(bool) override { return true; }
    bool getAutoExposure() override { return false; }
    bool getExposureRange(int& low, int& high) override { low = 100; high = 50000; return true; }
    std::vector<cv::Mat> captureMultiExposureImages(const std::vector<int>& values) override {
        ++acquisitions;
        if (acquiring) acquiring();
        std::vector<cv::Mat> frames;
        for (int value : values) frames.emplace_back(32, 32, CV_8UC3, cv::Scalar(value / 100, 80, 100));
        if (incomplete) frames.pop_back();
        return frames;
    }
};
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        QTemporaryDir temp;
        require(temp.isValid(), "temporary directory failed");
        Camera camera;
        std::atomic<bool> cancelled{false};
        const auto time = QDateTime::fromString("2026-11-03T23:59:59.999", Qt::ISODateWithMs);
        const std::array<double, 6> pose{100, 200, 300, 180, 0, 0};
        auto readPose = [&] { return pose; };
        auto capture = [&](const QString& root, const std::function<std::array<double, 6>()>& reader) {
            return collection::captureAndSave(camera, root, time, {5000, 8500}, {}, reader, cancelled);
        };
        const auto first = capture(temp.path(), readPose);
        require(first.complete && QFileInfo::exists(first.path), "valid capture incomplete");
        require(QFileInfo(first.path).dir().dirName() == "2026-11-03", "capture date changed");
        require(QRegularExpression("^capture_20261103_235959_999_[0-9a-f]{8}_fused\\.jpg$")
                    .match(QFileInfo(first.path).fileName()).hasMatch(), "existing filename format changed");
        require(cv::imread(first.path.toStdString()).size() == cv::Size(32, 32), "JPG invalid");
        QFile jpg(first.path);
        require(jpg.open(QIODevice::ReadOnly) && jpg.read(2) == QByteArray::fromHex("ffd8"),
                "default image is not JPEG encoded");
        jpg.close();
        const auto json = record(jsonPath(first.path));
        require(json.size() == 6 && json["x"].toDouble() == 100 && json["rz"].toDouble() == 0,
                "existing six-field pose format changed");
        const auto second = capture(temp.path(), readPose);
        require(second.complete && second.path != first.path && QFileInfo::exists(first.path), "duplicate shutter overwrote image");

        const auto noRobot = capture(temp.path(), {});
        require(!noRobot.complete && !noRobot.path.isEmpty() && record(jsonPath(noRobot.path))["x"].isNull(),
                "manual image without robot lost or automatic success fabricated");
        const auto rpc = capture(temp.path(), []() -> std::array<double, 6> { throw std::runtime_error("RPC timeout"); });
        require(!rpc.complete && QFileInfo::exists(rpc.path) && rpc.message.contains("RPC timeout"),
                "RPC failure blocked manual image or enabled next automatic movement");
        const auto invalid = capture(temp.path(), [&] { auto p = pose; p[0] = std::numeric_limits<double>::quiet_NaN(); return p; });
        require(!invalid.complete && record(jsonPath(invalid.path))["x"].isNull(), "nonfinite pose accepted");
        const int before = camera.acquisitions;
        const auto exposure = collection::captureAndSave(camera, temp.path(), time, {1, 8500}, {}, readPose, cancelled);
        require(exposure.path.isEmpty() && camera.acquisitions == before, "unsafe exposure acquired");
        camera.incomplete = true;
        require(capture(temp.path(), readPose).path.isEmpty(), "incomplete bracket saved");
        camera.incomplete = false;
        camera.acquiring = [&] { cancelled = true; };
        require(capture(temp.path(), readPose).path.isEmpty(), "cancelled capture saved");
        cancelled = false; camera.acquiring = {};

        const auto blocked = temp.filePath("blocked");
        QFile blocker(blocked); require(blocker.open(QIODevice::WriteOnly), "cannot create blocked directory"); blocker.close();
        const auto failed = capture(blocked, readPose);
        require(!failed.complete && failed.path.isEmpty(), "failed image save marked successful");

        const auto brokenRoot = temp.filePath("metadata-failure");
        const auto broken = capture(brokenRoot, [&] {
            // Let the image commit, then prevent its pose sidecar from committing.
            QDir day(QDir(brokenRoot).filePath("2026-11-03"));
            for (int i = 0; i < 5000; ++i) {
                const auto images = day.entryList({"*.jpg"}, QDir::Files);
                if (!images.isEmpty()) {
                    require(QDir().mkdir(jsonPath(day.filePath(images[0]))), "cannot block metadata path");
                    return pose;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            throw std::runtime_error("image did not commit");
        });
        require(!broken.complete && QFileInfo::exists(broken.path) && broken.message.contains("法兰位姿文件保存失败"),
                "metadata failure discarded image or allowed automatic continuation");

        collection::UndistortionCalibration calibration;
        calibration.cameraMatrix = (cv::Mat_<double>(3,3) << 30,0,16, 0,30,16, 0,0,1);
        calibration.distortion = cv::Mat::zeros(1, 5, CV_64F);
        calibration.calibratedSize = {32,32};
        const auto maps = std::make_shared<collection::UndistortionMaps>(calibration, cv::Size(32,32), "");
        const auto corrected = collection::captureAndSave(camera, temp.path(), time, {5000,8500}, maps, readPose, cancelled);
        const QDir day(QDir(temp.path()).filePath("2026-11-03"));
        require(corrected.complete && QFileInfo(corrected.path).dir().absolutePath() == day.filePath("undistorted") &&
                corrected.path.endsWith("_fused_undistorted.jpg") &&
                record(jsonPath(corrected.path))["x"].toDouble() == pose[0] &&
                day.exists("undistorted/pixel_frame.json") && !day.exists("raw") &&
                !day.exists("T_base_flange.json") && !day.exists("undistorted/T_base_flange.json"),
                "default corrected capture wrote extra outputs or omitted required metadata");
        const auto configuredRoot = temp.filePath("configured");
        const auto correctedOnly = collection::captureAndSave(camera, configuredRoot, time,
            {5000,8500}, maps, readPose, cancelled, {}, {"P01", false});
        const QDir configuredDay(QDir(configuredRoot).filePath("2026-11-03"));
        require(correctedOnly.complete && correctedOnly.path == configuredDay.filePath(
                    "undistorted/capture_20261103_235959_999_P01_fused_undistorted.jpg") &&
                QFileInfo::exists(jsonPath(correctedOnly.path)) &&
                configuredDay.exists("undistorted/pixel_frame.json") &&
                !QFileInfo::exists(configuredDay.filePath("raw")),
                "corrected-only capture created an original or omitted a corrected record");
        const auto configuredPair = collection::captureAndSave(camera, configuredRoot, time,
            {5000,8500}, maps, readPose, cancelled, {}, {"P02", true});
        const auto configuredRaw = configuredDay.filePath("raw/capture_20261103_235959_999_P02_fused.jpg");
        require(configuredPair.complete && QFileInfo::exists(configuredRaw) &&
                record(jsonPath(configuredRaw)) == record(jsonPath(configuredPair.path)),
                "checked RAW option did not save a matching original");
        const QDir group = QFileInfo(correctedOnly.path).dir();
        require(group == QFileInfo(configuredPair.path).dir() &&
                group.entryList({"*pixel_frame.json"}, QDir::Files) == QStringList{"pixel_frame.json"},
                "matching shots must share one record without per-image sidecars");
        const auto otherCamera = std::make_shared<collection::UndistortionMaps>(calibration, cv::Size(32,32), "B");
        const auto switched = collection::captureAndSave(camera, configuredRoot, time,
            {5000,8500}, otherCamera, readPose, cancelled, {}, {"P04", false, collection::ImageSaveFormat::Png});
        const QDir otherGroup = QFileInfo(switched.path).dir();
        require(switched.complete && otherGroup != group && otherGroup.dirName().startsWith("frame_") &&
                record(otherGroup.filePath("pixel_frame.json"))["camera_serial"].toString() == "B" &&
                QFileInfo::exists(jsonPath(switched.path)) && !otherGroup.exists("T_base_flange.json"),
                "changed camera reused old geometry or split pose and image");
        const auto again = collection::captureAndSave(camera, configuredRoot, time,
            {5000,8500}, otherCamera, readPose, cancelled, {}, {"P05", false});
        require(again.complete && QFileInfo(again.path).dir() == otherGroup,
                "same camera did not reuse its group across JPG/PNG captures");
        require(QFile::remove(otherGroup.filePath("pixel_frame.json")), "cannot simulate missing record");
        const auto incomplete = collection::captureAndSave(camera, configuredRoot, time,
            {5000,8500}, otherCamera, readPose, cancelled, {}, {"P06", true});
        require(!incomplete.complete && incomplete.path.isEmpty() &&
                otherGroup.entryList({"*P06*"}).isEmpty() && QDir(configuredDay.filePath("raw")).entryList({"*P06*"}).isEmpty(),
                "unverified group allowed partial capture or automatic continuation");
        const auto differentFormat = collection::captureAndSave(camera, configuredRoot, time,
            {5000,8500}, maps, readPose, cancelled, {}, {"P02", true, collection::ImageSaveFormat::Png});
        require(!differentFormat.complete && differentFormat.path.isEmpty() &&
                differentFormat.message.contains("图片文件已存在"),
                "a different extension allowed a duplicate image stem");
        const auto noCorrection = collection::captureAndSave(camera, configuredRoot, time,
            {5000,8500}, {}, readPose, cancelled, {}, {"P03", false});
        require(noCorrection.complete && noCorrection.path == configuredDay.filePath(
                    "capture_20261103_235959_999_P03_fused.jpg") && QFileInfo::exists(noCorrection.path),
                "unchecked RAW option suppressed the only image without correction");
        int stage = 0;
        collection::ExposureCameraGate gate{
            [&] { require(stage == 0, "preview suspended twice"); stage = 1; },
            [&] { require(stage == 1, "preview resumed out of order"); stage = 2; }};
        camera.acquiring = [&] { require(stage == 1, "exposure changed before the preview frame was released"); };
        const auto gated = collection::captureAndSave(camera, temp.path(), time, {5000, 8500}, {}, readPose, cancelled, gate);
        require(gated.complete && stage == 2, "preview did not resume after the exposure was restored");
        stage = 0; camera.incomplete = true;
        const auto gatedGap = collection::captureAndSave(camera, temp.path(), time, {5000, 8500}, {}, readPose, cancelled, gate);
        require(!gatedGap.complete && gatedGap.path.isEmpty() && stage == 2, "incomplete exposure left preview suspended");
        stage = 0; camera.incomplete = false;
        camera.acquiring = [&] { throw std::runtime_error("exposure failed"); };
        const auto gatedError = collection::captureAndSave(camera, temp.path(), time, {5000, 8500}, {}, readPose, cancelled, gate);
        require(!gatedError.complete && gatedError.path.isEmpty() && stage == 2 && gatedError.message.contains("exposure failed"),
                "exposure exception left preview suspended");
        camera.acquiring = {};

        // Dual-camera parallel capture & paired saving under <date>/cam1 and <date>/cam2
        Camera cam1, cam2;
        std::atomic<int> inFlight{0};
        std::atomic<bool> overlapped{false};
        cam1.acquiring = [&] {
            ++inFlight;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (inFlight.load() < 2 && std::chrono::steady_clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            if (inFlight.load() >= 2) overlapped = true;
            --inFlight;
        };
        cam2.acquiring = [&] {
            ++inFlight;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (!overlapped.load() && std::chrono::steady_clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            --inFlight;
        };
        collection::UndistortionCalibration cal2;
        cal2.cameraMatrix = (cv::Mat_<double>(3, 3) << 28, 0, 16, 0, 28, 16, 0, 0, 1);
        cal2.distortion = cv::Mat::zeros(1, 5, CV_64F);
        cal2.calibratedSize = {32, 32};
        const auto maps2 = std::make_shared<collection::UndistortionMaps>(cal2, cv::Size(32, 32), "CAM2");

        const QString dualRoot = temp.filePath("dual-out");
        const auto dualBoth = collection::captureDualAndSave(
            cam1, cam2, dualRoot, time, {5000, 8500}, {6000, 9500},
            maps, maps2, readPose, cancelled, {}, {"P01", true, collection::ImageSaveFormat::Png});
        const QDir dualDay(QDir(dualRoot).filePath("2026-11-03"));
        const QDir stereo(dualDay.filePath("stereo"));
        const QDir firstPairDir(stereo.filePath("capture_20261103_235959_999_P01_fused"));
        const QString expectedCam1 = firstPairDir.filePath("left.png");
        const auto pair = record(stereo.filePath("pair.json"));
        require(overlapped.load(), "dual cameras did not acquire in parallel");
        require(dualBoth.complete && dualBoth.path1 == expectedCam1 && dualBoth.path2 == firstPairDir.filePath("right.png") &&
                firstPairDir.exists("left.png") && firstPairDir.exists("right.png") &&
                firstPairDir.exists("raw/left.png") && firstPairDir.exists("raw/right.png") &&
                record(firstPairDir.filePath("flange.json")) == json &&
                firstPairDir.entryList({"*.json"}, QDir::Files).size() == 1 &&
                pair["right"].toObject()["camera_serial"] == "CAM2" &&
                pair["left"].toObject()["original_camera_matrix"] != pair["right"].toObject()["original_camera_matrix"],
                "dual paired output layout or metadata mismatch");
        collection::CoordinateRecord imported;
        require(collection::loadCoordinateRecord(firstPairDir.filePath("flange.json"), imported).isEmpty() &&
                imported.kind == "flange", "paired flange file not recognized for coordinate import");
        QFile png(expectedCam1);
        require(png.open(QIODevice::ReadOnly) && png.read(8) == QByteArray::fromHex("89504e470d0a1a0a"),
                "selected PNG is not losslessly encoded as PNG");
        png.close();
        cam1.acquiring = {};
        cam2.acquiring = {};

        const auto capturePair = [&](const QString& label, const auto& reader) {
            return collection::captureDualAndSave(cam1, cam2, dualRoot, time,
                {5000, 8500}, {6000, 9500}, maps, maps2, reader, cancelled, {}, {label, false});
        };
        const auto secondPair = capturePair("P02", readPose);
        const auto secondGroup = QFileInfo(secondPair.path1).dir();
        require(secondPair.complete && secondGroup.exists("../pair.json") &&
                secondGroup.exists("left.jpg") && secondGroup.exists("right.jpg") &&
                !secondGroup.exists("raw") && !secondGroup.exists("pair.json") &&
                !secondGroup.exists("left.json") && !secondGroup.exists("right.json") &&
                stereo.entryList({"capture_*"}, QDir::Dirs).size() == 2,
                "JPG or RAW selection split the shared pair record or duplicated pose");
        const auto conflict = capturePair("P01", readPose);
        require(!conflict.complete && conflict.path1.isEmpty() && conflict.path2.isEmpty() &&
                conflict.message.contains("已存在") && !firstPairDir.exists("left.jpg") &&
                firstPairDir.exists("right.png") && record(firstPairDir.filePath("flange.json")) == json,
                "existing pair overwritten by second format");

        const auto mixed = collection::captureDualAndSave(cam1, cam2, dualRoot, time,
            {5000, 8500}, {6000, 9500}, maps, {}, readPose, cancelled, {}, {"P03", true});
        const QDir mixedGroup = QFileInfo(mixed.path1).dir();
        const auto mixedPair = record(mixedGroup.filePath("../pair.json"));
        require(mixed.complete && mixed.path1.contains("/stereo/frame_") &&
                mixedGroup.exists("left.jpg") && mixedGroup.exists("right.jpg") &&
                mixedGroup.exists("raw/left.jpg") && !mixedGroup.exists("raw/right.jpg") &&
                mixedPair["right"].toObject()["pixel_frame"] == "raw" &&
                record(stereo.filePath("pair.json")) == pair,
                "mixed geometry changed original calibration or duplicated an uncorrected image");

        cam2.incomplete = true;
        const auto dualIncomplete = capturePair("P04", readPose);
        require(!dualIncomplete.complete && dualIncomplete.path1.isEmpty() && dualIncomplete.path2.isEmpty() &&
                !stereo.exists("capture_20261103_235959_999_P04_fused"), "incomplete cam2 saved half pair");
        cam2.incomplete = false;

        // Hold the flange RPC until both staged images exist. Block the last write
        // or cancel to verify that no group becomes visible prematurely.
        for (const bool cancel : {false, true}) {
            bool sawStagedPair = false;
            const auto failedPair = capturePair("P05", [&] {
                for (int i = 0; i < 5000; ++i) {
                    const auto dirs = stereo.entryList({".pending-*"}, QDir::Dirs | QDir::Hidden);
                    if (!dirs.isEmpty()) {
                        const QDir staging(stereo.filePath(dirs.first()));
                        if (staging.exists("left.jpg") && staging.exists("right.jpg")) {
                            sawStagedPair = !stereo.exists("capture_20261103_235959_999_P05_fused");
                            if (cancel) cancelled = true;
                            else require(staging.mkdir("flange.json"), "cannot block flange record");
                            return pose;
                        }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                throw std::runtime_error("staged pair missing");
            });
            cancelled = false;
            require(sawStagedPair && !failedPair.complete && failedPair.path1.isEmpty() && failedPair.path2.isEmpty() &&
                    failedPair.message.contains(cancel ? "已取消" : "法兰位姿文件保存失败") &&
                    !stereo.exists("capture_20261103_235959_999_P05_fused") &&
                    stereo.entryList({".pending-*"}, QDir::Dirs | QDir::Hidden).isEmpty(),
                    "failed or cancelled pair became visible or left staged files");
        }
        const auto dualNoPose = collection::captureDualAndSave(
            cam1, cam2, dualRoot, time, {5000, 8500}, {6000, 9500},
            {}, {}, []() -> std::array<double, 6> { throw std::runtime_error("RPC timeout"); },
            cancelled, {}, {"P06", true});
        const auto rawGroup = QFileInfo(dualNoPose.path1).dir();
        require(!dualNoPose.complete && rawGroup.exists("left.jpg") && rawGroup.exists("right.jpg") &&
                !rawGroup.exists("raw") && record(rawGroup.filePath("flange.json"))["x"].isNull() &&
                dualNoPose.message.contains("RPC timeout"),
                "dual pose RPC failure did not degrade to null or reported complete");

        std::cout << "Capture format, pose degradation, cancellation, commit barriers and undistorted pairs passed\n";
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
