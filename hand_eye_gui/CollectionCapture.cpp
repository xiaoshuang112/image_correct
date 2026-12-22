#include "CollectionCapture.hpp"
#include "CollectionImageRecord.hpp"
#include "CollectionPoseRecord.hpp"
#include "utils/collection_undistortion.hpp"
#include "utils/collection_utils.hpp"
#include <QDir>
#include <QFile>
#include <QLockFile>
#include <QScopeGuard>
#include <QJsonArray>
#include <QTemporaryDir>
#include <QUuid>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <future>
#include <stdexcept>

namespace collection {
namespace {
struct CameraOutputLayout {
    bool saveOriginal;
    QString rawPath;
    QString correctedPath;
};

QString captureId(const QDateTime& time, const QString& pointLabel) {
    const auto label = pointLabel.isEmpty()
        ? QUuid::createUuid().toString(QUuid::WithoutBraces).left(8) : pointLabel;
    return time.toString("HHmmss_zzz") + "_" + label;
}

void publishStereoCapture(const QDir& parent, const QDir& staging, const QString& id,
                          const QStringList& images, const std::atomic<bool>& cancelled) {
    QLockFile lock(parent.filePath("." + id + ".lock"));
    if (!lock.tryLock(1000))
        throw std::runtime_error("同名双相机图片正在保存");
    const QString pose = id + ".json";
    if (parent.exists(pose))
        throw std::runtime_error("双相机位姿文件已存在，本次不覆盖");
    for (const auto& side : {"_L", "_R"}) {
        for (const auto& ext : {".jpg", ".png"}) {
            const auto name = id + side + ext;
            if (parent.exists(name) || parent.exists("raw/" + name))
                throw std::runtime_error("双相机图片已存在，本次不覆盖");
        }
    }
    if (staging.exists("raw") && !parent.mkpath("raw"))
        throw std::runtime_error("无法创建原始融合图目录");

    // The shared pose is the commit marker. Readers can ignore images until it appears.
    QStringList published;
    auto rollback = qScopeGuard([&] {
        for (const auto& path : published) QFile::remove(path);
    });
    for (const auto& name : images + QStringList{pose}) {
        if (cancelled.load()) throw std::runtime_error("拍照已取消");
        const QString destination = parent.filePath(name);
        QFile source(staging.filePath(name));
        if (!source.rename(destination))
            throw std::runtime_error(("双相机文件提交失败：" + name + " · " + source.errorString()).toStdString());
        published << destination;
    }
    rollback.dismiss();
}

CameraOutputLayout prepareCameraOutputLayout(const QString& baseDir, const QString& stem,
    const std::shared_ptr<const UndistortionMaps>& undistortion, const CaptureNaming& naming) {
    const QString rawDirectory = undistortion ? QDir(baseDir).filePath("raw") : baseDir;
    const QString suffix = QStringLiteral(".") + imageFileExtension(naming.format);
    CameraOutputLayout layout{!undistortion || naming.saveOriginal, QDir(rawDirectory).filePath(stem + suffix), {}};
    if (layout.saveOriginal && !QDir().mkpath(rawDirectory))
        throw std::runtime_error("无法创建图片保存子目录");
    if (undistortion) {
        const auto dir = prepareUndistortedDirectory(QDir(baseDir).filePath("undistorted"), undistortion->geometry());
        layout.correctedPath = QDir(dir).filePath(stem + "_undistorted" + suffix);
    }
    return layout;
}

bool readFlangeFromFuture(std::future<std::array<double, 6>>& poseRead,
                          std::array<double, 6>& pose, QString& poseError) {
    if (!poseRead.valid()) return false;
    try {
        pose = poseRead.get();
        const bool valid = std::all_of(pose.begin(), pose.end(),
                                       [](double v) { return std::isfinite(v); });
        if (!valid) poseError = "法兰位姿包含无效数值，本张位姿为空";
        return valid;
    } catch (const std::exception& error) {
        poseError = "法兰位姿读取异常：" + QString::fromUtf8(error.what());
    } catch (...) {
        poseError = "法兰位姿读取发生未知异常";
    }
    return false;
}

QString recordCameraPoses(const QString& primaryPath, const CameraOutputLayout& layout, const double* posePtr) {
    QStringList warnings;
    const auto recordError = saveFlangePoseRecord(primaryPath, posePtr);
    if (!recordError.isEmpty()) warnings << recordError;
    if (layout.saveOriginal && primaryPath != layout.rawPath) {
        const auto rawError = saveFlangePoseRecord(layout.rawPath, posePtr);
        if (!rawError.isEmpty()) warnings << rawError;
    }
    return warnings.join("；");
}
}  // namespace

void checkCaptureExposures(AICamera& camera, const std::vector<int>& exposures) {
    int minimum = 0, maximum = 0;
    if (!camera.getExposureRange(minimum, maximum))
        throw std::runtime_error("无法读取相机曝光范围");
    for (int exposure : exposures)
        if (exposure < minimum || exposure > maximum)
            throw std::runtime_error(QString("曝光 %1 μs 超出相机范围 %2～%3 μs")
                .arg(exposure).arg(minimum).arg(maximum).toStdString());
}

CaptureResult captureAndSave(AICamera& camera, const QString& outputDirectory,
    const QDateTime& captureTime, const std::vector<int>& exposures,
    const std::shared_ptr<const UndistortionMaps>& undistortion,
    const std::function<std::array<double, 6>()>& readFlange,
    const std::atomic<bool>& cancelled, ExposureCameraGate gate, CaptureNaming naming) {
    CaptureResult result;
    const auto checkCancelled = [&] {
        if (cancelled.load()) throw std::runtime_error("拍照已取消");
    };
    try {
        checkCancelled();
        checkCaptureExposures(camera, exposures);
        std::future<std::array<double, 6>> poseRead;
        QString poseError;
        try {
            if (readFlange) poseRead = std::async(std::launch::async, readFlange);
            else poseError = "机器人未连接，本张法兰位姿为空";
        } catch (const std::exception& error) {
            poseError = "无法启动法兰位姿读取：" + QString::fromUtf8(error.what());
        }
        bool suspended = false;
        if (gate.suspend) {
            gate.suspend();
            suspended = true;
        }
        const auto resume = [&] {
            if (!suspended || !gate.resume) return;
            suspended = false;
            try { gate.resume(); }
            catch (...) {}
        };
        std::vector<cv::Mat> frames;
        try {
            checkCancelled();
            frames = camera.captureMultiExposureImages(exposures);
            resume();
        } catch (...) {
            resume();
            throw;
        }
        checkCancelled();
        if (frames.size() != exposures.size())
            throw std::runtime_error("未采齐全部曝光帧，本次未保存图片");
        const auto fused = fuseMertens(frames);
        const cv::Mat corrected = undistortion ? undistortion->apply(fused) : cv::Mat();
        checkCancelled();
        const QString directory = QDir(outputDirectory).filePath(captureTime.toString("yyyy-MM-dd"));
        const auto stem = "capture_" + captureTime.toString("yyyyMMdd_") + captureId(captureTime, naming.pointLabel) + "_fused";
        const auto layout = prepareCameraOutputLayout(directory, stem, undistortion, naming);
        checkCancelled();
        result.path = saveCaptureImages(fused, corrected, layout.rawPath, layout.correctedPath, layout.saveOriginal);
        result.message = undistortion ? (layout.saveOriginal ? "多曝光融合及去畸变完成，校正图与原始图已保存"
                                                      : "多曝光融合及去畸变完成，校正图已保存")
                                     : "多曝光融合完成，图片已保存";
        // Keep manual captures even when pose/metadata fails; automatic motion
        // may continue only when complete is true. Wait for the RPC before returning.
        try {
            std::array<double, 6> pose{};
            const bool valid = readFlangeFromFuture(poseRead, pose, poseError);
            QStringList warnings;
            const auto metaErr = recordCameraPoses(result.path, layout, valid ? pose.data() : nullptr);
            if (!metaErr.isEmpty()) warnings << metaErr;
            if (!poseError.isEmpty()) warnings << poseError;
            result.complete = valid && warnings.isEmpty();
            if (!warnings.isEmpty()) result.message = warnings.join("；");
        } catch (const std::exception& error) {
            result.message = "图片已保存，法兰位姿记录失败：" + QString::fromUtf8(error.what());
        } catch (...) { result.message = "图片已保存，法兰位姿记录发生未知异常"; }
    } catch (const std::exception& error) {
        result.message = QString::fromUtf8(error.what());
    } catch (...) { result.message = "拍照发生未知异常"; }
    return result;
}

DualCaptureResult captureDualAndSave(
    AICamera& camera1, AICamera& camera2,
    const QString& outputDirectory, const QDateTime& captureTime,
    const std::vector<int>& exposures1, const std::vector<int>& exposures2,
    const std::shared_ptr<const UndistortionMaps>& undistortion1,
    const std::shared_ptr<const UndistortionMaps>& undistortion2,
    const std::function<std::array<double, 6>()>& readFlange,
    const std::atomic<bool>& cancelled,
    ExposureCameraGate gate, CaptureNaming naming) {
    DualCaptureResult result;
    const auto checkCancelled = [&] {
        if (cancelled.load()) throw std::runtime_error("拍照已取消");
    };
    try {
        checkCancelled();
        try {
            checkCaptureExposures(camera1, exposures1);
        } catch (const std::exception& error) {
            throw std::runtime_error(("相机 1：" + QString::fromUtf8(error.what())).toStdString());
        }
        try {
            checkCaptureExposures(camera2, exposures2);
        } catch (const std::exception& error) {
            throw std::runtime_error(("相机 2：" + QString::fromUtf8(error.what())).toStdString());
        }
        std::future<std::array<double, 6>> poseRead;
        QString poseError;
        try {
            if (readFlange) poseRead = std::async(std::launch::async, readFlange);
            else poseError = "机器人未连接，本组法兰位姿为空";
        } catch (const std::exception& error) {
            poseError = "无法启动法兰位姿读取：" + QString::fromUtf8(error.what());
        }
        bool suspended = false;
        if (gate.suspend) {
            gate.suspend();
            suspended = true;
        }
        const auto resume = [&] {
            if (!suspended || !gate.resume) return;
            suspended = false;
            try { gate.resume(); }
            catch (...) {}
        };
        std::vector<cv::Mat> frames1, frames2;
        try {
            checkCancelled();
            auto future1 = std::async(std::launch::async, [&] {
                return camera1.captureMultiExposureImages(exposures1);
            });
            auto future2 = std::async(std::launch::async, [&] {
                return camera2.captureMultiExposureImages(exposures2);
            });
            std::exception_ptr firstError;
            try {
                frames1 = future1.get();
            } catch (...) {
                firstError = std::current_exception();
            }
            try {
                frames2 = future2.get();
            } catch (...) {
                if (!firstError) firstError = std::current_exception();
            }
            resume();
            if (firstError) std::rethrow_exception(firstError);
        } catch (...) {
            resume();
            throw;
        }
        checkCancelled();
        if (frames1.size() != exposures1.size()) {
            const auto err = camera1.lastError().message;
            throw std::runtime_error(err.empty()
                ? "相机 1 未采齐全部曝光帧，本次未保存图片"
                : "相机 1 未采齐全部曝光帧：" + err);
        }
        if (frames2.size() != exposures2.size()) {
            const auto err = camera2.lastError().message;
            throw std::runtime_error(err.empty()
                ? "相机 2 未采齐全部曝光帧，本次未保存图片"
                : "相机 2 未采齐全部曝光帧：" + err);
        }
        const cv::Mat fused1 = fuseMertens(frames1);
        const cv::Mat fused2 = fuseMertens(frames2);
        const cv::Mat corrected1 = undistortion1 ? undistortion1->apply(fused1) : cv::Mat();
        const cv::Mat corrected2 = undistortion2 ? undistortion2->apply(fused2) : cv::Mat();
        checkCancelled();

        const QDir day(QDir(outputDirectory).filePath(captureTime.toString("yyyy-MM-dd")));
        const auto viewRecord = [](const AICamera& camera, const cv::Mat& fused,
                                   const std::shared_ptr<const UndistortionMaps>& maps) {
            if (maps) return pixelFrameRecord(maps->geometry());
            const auto audit = camera.getDeviceAuditInfo();
            QJsonObject record{
                {"camera_serial", QString::fromStdString(audit.serial)},
                {"pixel_frame", "raw"},
                {"output_size_wh", QJsonArray{fused.cols, fused.rows}}
            };
            if (audit.orientation.reverseX) record["camera_reverse_x"] = *audit.orientation.reverseX;
            if (audit.orientation.reverseY) record["camera_reverse_y"] = *audit.orientation.reverseY;
            return record;
        };
        const QDir parent(prepareStereoDirectory(day.filePath("stereo"),
            viewRecord(camera1, fused1, undistortion1), viewRecord(camera2, fused2, undistortion2)));
        const QString id = captureId(captureTime, naming.pointLabel);
        QTemporaryDir pending(parent.filePath(".pending-XXXXXX"));
        if (!pending.isValid())
            throw std::runtime_error("无法创建双相机临时目录");
        const QDir staging(pending.path());
        if (naming.saveOriginal && (undistortion1 || undistortion2) && !staging.mkdir("raw"))
            throw std::runtime_error("无法创建原始融合图目录");
        const QString suffix = QStringLiteral(".") + imageFileExtension(naming.format);
        const auto left = id + "_L" + suffix;
        const auto right = id + "_R" + suffix;
        QStringList images;
        const auto saveView = [&](const QString& name, const cv::Mat& fused, const cv::Mat& corrected) {
            checkCancelled();
            const QString primary = staging.filePath(name);
            const QString raw = corrected.empty() ? primary : staging.filePath("raw/" + name);
            saveCaptureImages(fused, corrected, raw, primary, naming.saveOriginal);
            if (naming.saveOriginal && !corrected.empty()) images << "raw/" + name;
            images << name;
        };
        saveView(left, fused1, corrected1);
        saveView(right, fused2, corrected2);

        std::array<double, 6> pose{};
        const bool valid = readFlangeFromFuture(poseRead, pose, poseError);
        checkCancelled();
        const auto error = saveFlangePoseRecord(staging.filePath(id + ".json"), valid ? pose.data() : nullptr);
        if (!error.isEmpty()) throw std::runtime_error(error.toStdString());
        publishStereoCapture(parent, staging, id, images, cancelled);
        result.path1 = parent.filePath(left);
        result.path2 = parent.filePath(right);
        result.complete = valid;
        result.message = "双相机图片已成对保存";
        if (!poseError.isEmpty()) result.message += "；" + poseError;
    } catch (const std::exception& error) {
        result.message = QString::fromUtf8(error.what());
    } catch (...) {
        result.message = "双相机拍照发生未知异常";
    }
    return result;
}
} // namespace collection
