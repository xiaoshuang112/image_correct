#include "hand_eye_gui/CollectionController.hpp"
#include "hand_eye_gui/AutoMetering.hpp"
#include <set>
#include "hand_eye_gui/CameraImageProvider.hpp"
#include "hand_eye_gui/NinePointCapture.hpp"
#include "hand_eye_gui/config_resolver.hpp"
#include "utils/collection_undistortion.hpp"
#include <QApplication>
#include <QFileDialog>
#include <QFile>
#include <QDir>
#include <QDirIterator>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QElapsedTimer>
#include <QTemporaryDir>
#include <QSettings>
#include <QClipboard>
#include <QDateTime>
#include <algorithm>
#include <array>
#include <atomic>
#include <functional>
#include <cstring>
#include <limits>
#include <iostream>
#include <stdexcept>
#include <thread>

void testCollectionSettings();

namespace {
void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
void waitFor(const std::function<bool()>& ready, int timeoutMs = 6000) {
    QElapsedTimer timer; timer.start();
    while (!ready() && timer.elapsed() < timeoutMs) {
        QCoreApplication::processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    require(ready(), "controller transition timed out");
}
const auto sdkError = static_cast<CRresult>(1);
struct Robot {
    std::array<double, 6> pose{100, 200, 300, 180, 0, 0};
    std::array<double, 6> joints{};
    bool allowJointMove = false;
    std::atomic<int> jointMoves{0};
    std::atomic<bool> moving{false}, stopWorks{false}, statusFails{false};
    std::atomic<int> lines{0}, stops{0}, destroys{0}, unexpected{0}, acceptLines{-1};
    std::atomic<double> lastSpeed{0};
    std::atomic<int> readDelayMs{0}, activeReads{0}, toolReads{0}, destroyDuringRead{0};
    std::atomic<bool> invalidPose{false}, poseReadFails{false};
    bool createWorks = false, powerFails = false;
    std::atomic<int> mode{Enable}, creates{0}, resets{0}, powers{0}, enables{0};
    CRresult destroyCode = sucess;
    CRresult stopCode = sdkError;
    bool failLine = true;
    void reset() {
        pose = {100, 200, 300, 180, 0, 0};
        joints.fill(0);
        allowJointMove = false;
        jointMoves = 0;
        moving = stopWorks = statusFails = false;
        lines = stops = destroys = unexpected = 0; acceptLines = -1;
        lastSpeed = 0;
        destroyCode = sucess;
        stopCode = sdkError; failLine = true;
        readDelayMs = activeReads = toolReads = destroyDuringRead = 0;
        invalidPose = poseReadFails = false;
        createWorks = powerFails = false;
        mode = Enable; creates = resets = powers = enables = 0;
    }
} robot;
class Camera : public AICamera {
public:
    std::atomic<int> previewReads{0}, activePreviewReads{0};
    std::atomic<bool> blockPreview{false}, releasePreview{false}, previewOnGui{false}, captureOverlapped{false};
    std::atomic<bool> exposureRangeRead{false}, blockCapture{false}, releaseCapture{false}, captureEntered{false};
    const std::thread::id guiThread = std::this_thread::get_id();
    std::mutex previewMutex;
    cv::Mat previewFrame;
    MeteringState meter{10000,3,500,50000,0,12};
    int pulse=490, writes=0;
    MeteringState meteringState() override { return meter; }
    void setMetering(double us,double gain) override { meter.exposure=us; meter.gain=gain; }
    void setLightPulse(int v) override { ++writes; pulse=v; }
    int lightPulse() override { return pulse; }
    Camera() : AICamera(CameraConfig{}) {}
    void setPreviewFrame(const cv::Mat& frame) {
        std::lock_guard<std::mutex> lock(previewMutex);
        previewFrame = frame.clone();
    }
    bool open() override { return true; }
    void close() override {}
    bool isOpened() const override { return true; }
    cv::Mat captureOneFrame(int) override {
        ++activePreviewReads;
        previewOnGui = std::this_thread::get_id() == guiThread;
        ++previewReads;
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (blockPreview && !releasePreview && std::chrono::steady_clock::now() < until)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        cv::Mat frame;
        {
            std::lock_guard<std::mutex> lock(previewMutex);
            frame = previewFrame.clone();
        }
        --activePreviewReads;
        return frame;
    }
    bool setColorExposureTime(int) override { return true; }
    int getColorExposureTime() override { return 5000; }
    bool setAutoExposure(bool) override { return true; }
    bool getAutoExposure() override { return false; }
    bool getExposureRange(int& low, int& high) override {
        low = 100;
        high = 50000;
        exposureRangeRead = true;
        return true;
    }
    std::vector<cv::Mat> captureMultiExposureImages(const std::vector<int>& values) override {
        captureEntered = true;
        captureOverlapped = activePreviewReads > 0;
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (blockCapture && !releaseCapture && std::chrono::steady_clock::now() < until)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        std::vector<cv::Mat> frames;
        for (int value : values) frames.emplace_back(32, 32, CV_8UC3, cv::Scalar(value / 100, 80, 100));
        return frames;
    }
};
}

// Inject devices only; exercise the real asynchronous controller and public API.
struct CollectionControllerTestAccess {
    static void verifyTeachPreferences() {
        CollectionController controller;
        require(controller.manualLinearSpeedMmS() == 10 && controller.manualAngularSpeedDegS() == 5 &&
                controller.previewPositiveX() == "none", "teaching defaults inherited automatic motion speed or annotations");
        controller.setManualSpeeds(0.1, 5);
        controller.setManualSpeeds(10, std::numeric_limits<double>::quiet_NaN());
        require(controller.manualLinearSpeedMmS() == 10 && controller.manualAngularSpeedDegS() == 5,
                "invalid teaching speeds were accepted");
        controller.setManualSpeeds(25, 7.5);
        require(controller.robotSpeedMmS() == 10, "manual speeds changed nine-point speed");
        for (const QString x : {"up", "right", "down", "left"}) {
            for (const QString y : {"none", "up", "right", "down", "left"}) {
                controller.setPreviewDirections(x, y);
                const auto result = controller.previewPositiveY();
                require(result != "none" && ((x == "up" || x == "down") != (result == "up" || result == "down")),
                        "preview directions lost orthogonality");
            }
        }
        controller.setPreviewDirections("none", "up");
        require(controller.previewPositiveY() == "none", "unsetting X retained Y annotation");
        controller.setPreviewDirections("right", "left");
        controller.setOrientationMode("euler");
        require(controller.orientationMode() == "euler" && controller.previewPositiveY() == "down", "teaching settings failed");
        const auto converted = controller.convertTcpPose("1,2,3,179.3,14.8,-0.1", "axis", "euler");
        require(converted["valid"].toBool() && converted["values"].toList().size() == 6, "native pose cannot convert to Euler");
        QStringList parts;
        for (auto value : converted["values"].toList()) parts << QString::number(value.toDouble(), 'g', 17);
        const auto back = controller.convertTcpPose(parts.join(','), "euler", "axis");
        collection::FlangePose actual{};
        for (int i = 0; i < 6; ++i) actual[i] = back["values"].toList()[i].toDouble();
        require(collection::flangeAtTarget(actual, {1,2,3,179.3,14.8,-0.1}, 0.00001), "format switch changed physical pose");
        require(!controller.convertTcpPose("1,2,3,0,90,0", "euler", "axis")["valid"].toBool(), "singular Euler input accepted");
        controller.finishTeachPreferences();
        CollectionController reloaded;
        reloaded.loadTeachPreferences();
        require(reloaded.manualLinearSpeedMmS() == 25 && reloaded.manualAngularSpeedDegS() == 7.5 &&
                reloaded.orientationMode() == "euler" && reloaded.previewPositiveX() == "right" &&
                reloaded.previewPositiveY() == "down", "teaching preferences did not roundtrip");
        require(robot.lines == 0 && robot.unexpected == 0, "format/preferences/annotations dispatched hardware work");
    }
    static void verifyTeaching(const QString& output) {
        CollectionController controller;
        prepare(controller, output);
        tools(controller);
        require(controller.beginTcpJog(0, 1, "axis") == 0, "jog accepted missing actual pose");
        controller.setSelectedTcp("ToolA");
        waitFor([&] { return controller.tcpPoseFresh(); });
        controller.setOrientationMode("euler");
        controller.copyCurrentTcpCoordinates("euler");
        require(QApplication::clipboard()->text().split(',').size() == 6, "copy current pose failed");
        auto session = controller.robotSession();
        controller.applyTcpSample(session, controller.m_tcpPoseGeneration, "ToolA", controller.tcpPoseValues(),
            {}, QDateTime::currentMSecsSinceEpoch() - 900);
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
        require(!controller.tcpPoseFresh() && controller.tcpDisplayPoseValues().isEmpty() &&
                controller.beginTcpJog(0, 1, "axis") == 0, "queued old sample was granted an extra second of validity");
        waitFor([&] { return controller.tcpPoseFresh(); });
        const auto token = controller.beginTcpJog(0, 1, "axis");
        require(token && controller.jogActive() && controller.collectionBusy() && controller.m_previewTimer->isActive(),
                "teaching did not lock or unnecessarily paused camera preview");
        require(controller.beginTcpJog(1, 1, "axis") == 0, "second press overlapped active jog");
        controller.setManualSpeeds(1000, 100);
        require(controller.manualLinearSpeedMmS() == 10, "speed changed during movement");
        waitFor([&] { return robot.lines > 0; });
        std::this_thread::sleep_for(std::chrono::milliseconds(300)); // Simulated GUI freeze: no renewals.
        controller.renewTcpJog(token); // A late timer must not revive the expired press.
        waitFor([&] { return !controller.collectionBusy(); });
        require(!controller.jogActive() && !controller.motionFault() && robot.stops > 0,
                "expired lease failed to stop, confirm and unlock");
        const auto lines = robot.lines.load();
        controller.renewTcpJog(token);
        require(robot.lines == lines, "finished press restarted from late heartbeat");
        waitFor([&] { return controller.tcpPoseFresh(); });
        const auto next = controller.beginTcpJog(1, -1, "axis");
        require(next && next != token, "new gesture reused stale lease token");
        controller.stopTcpJog(token);
        require(!controller.m_cancelRequested, "old release stopped a newer gesture");
        controller.stopTcpJog(next);
        waitFor([&] { return !controller.collectionBusy(); });
        require(!controller.motionFault(), "release failed to confirm stopped");
        waitFor([&] { return controller.tcpPoseFresh(); });
        robot.failLine = true; robot.stopWorks = false;
        require(controller.beginTcpJog(0, 1, "axis") != 0, "fault fixture jog did not start");
        waitFor([&] { return controller.motionFault(); });
        controller.disconnectRobot();
        require(controller.collectionBusy() && robot.destroys == 0 && controller.beginTcpJog(0, 1, "axis") == 0,
                "failed jog stop released fault lock");
        robot.stopWorks = true;
        controller.cancelCollectionOperation();
        waitFor([&] { return !controller.collectionBusy(); });
        require(!controller.motionFault(), "stop retry failed to unlock teaching");
    }
    static void verifyJointWorkflow(const QString& output) {
        CollectionController controller;
        prepare(controller, output);
        robot.allowJointMove = true;
        robot.joints = {-1, 2, -3, 4, -5, 6};
        waitFor([&] { return controller.jointAnglesReady(); });
        require(controller.selectedTcp().isEmpty() && controller.jointAngleValues()[2].toDouble() == -3,
                "joint telemetry required a TCP tool or showed the wrong angles");
        {
            std::lock_guard<std::mutex> lock(controller.robotSession()->mutex);
            robot.joints[2] = -3.25;
        }
        controller.saveJointAngles("home");
        waitFor([&] { return !controller.collectionBusy(); });
        QDirIterator saved(output, {"joint_home.json"}, QDir::Files, QDirIterator::Subdirectories);
        require(saved.hasNext(), "named joint point was not saved");
        QString target, error;
        QObject::connect(&controller, &CollectionController::coordinatesImported,
                         [&](const QString& values, const QString& kind, const QString&, const QString& failure) { if (kind == "joint") target = values; error = failure; });
        controller.importCoordinates(QUrl::fromLocalFile(saved.next()));
        waitFor([&] { return !controller.collectionBusy(); });
        require(error.isEmpty() && target == "-1,2,-3.25,4,-5,6" && !robot.jointMoves && !robot.lines,
                "saved joint point did not round-trip independently of motion");
        {
            std::lock_guard<std::mutex> lock(controller.robotSession()->mutex);
            robot.joints.fill(0);
        }
        controller.moveToJointAngles(target);
        waitFor([&] { return !controller.collectionBusy(); });
        require(robot.jointMoves == 1 && !robot.lines && !controller.motionFault(),
                "explicit joint motion did not use the joint SDK command");
        waitFor([&] { return controller.jointAnglesReady() && controller.jointAngleValues()[0].toDouble() == -1; });
    }
    static void verifyResponsivePreview(const QString& output) {
        CameraImageProvider provider;
        CollectionController controller;
        auto camera = std::make_shared<Camera>();
        camera->blockPreview = true;
        camera->previewFrame = cv::Mat(3036, 4024, CV_8UC3, cv::Scalar(10, 20, 30));
        controller.m_camera = camera;
        controller.m_cameraOpened = true;
        controller.m_imageProvider = &provider;
        controller.m_outputDirectory = output;
        controller.m_exposureList = "5000,8500";
        int published = 0;
        QObject::connect(&controller, &CollectionController::frameUpdated, [&] { ++published; });
        controller.startPreview();
        controller.onPreviewTick();
        waitFor([&] { return camera->previewReads > 0; });
        require(!camera->previewOnGui && camera->activePreviewReads == 1, "slow preview blocked the GUI thread before settings could open");
        for (int i = 0; i < 10; ++i) controller.onPreviewTick();
        require(camera->previewReads == 1, "preview work accumulated while a frame was still processing");
        controller.setPreviewVisible(false); // Same operation as entering settings.
        require(camera->activePreviewReads == 1 && published == 0, "settings waited for the frame or published it early");
        controller.m_previewFrameCount = 1;
        controller.capturePhoto();
        QTimer::singleShot(10, [&] { camera->releasePreview = true; });
        waitFor([&] { return !controller.collectionBusy(); });
        require(!camera->captureOverlapped && controller.savedImageCount() == 1 && published == 0,
                "capture raced preview, failed to save, or published a hidden frame");
        camera->previewFrame.setTo(cv::Scalar(11, 22, 33));
        controller.setPreviewVisible(true);
        waitFor([&] { return published > 0; });
        controller.stopPreview();
        const auto image = provider.requestImage({}, nullptr, {});
        require(image.width() <= 1280 && image.height() <= 960 && image.pixelColor(0, 0) == QColor(33, 22, 11),
                "preview was not resized/converted correctly before UI delivery");
        cv::Mat small(2, 3, CV_8UC3, cv::Scalar(11, 22, 33));
        const auto owned = CollectionController::makePreviewImage(small, QSize(1280, 960));
        require(small.at<cv::Vec3b>(0, 0) == cv::Vec3b(11, 22, 33), "preview conversion mutated capture pixels");
        small.release();
        require(owned.pixelColor(0, 0) == QColor(33, 22, 11), "preview image referenced released frame storage");
    }
    static void verifyCoordinateImport(const QString& directory) {
        CollectionController controller;
        robot.reset(); robot.failLine = false; robot.stopWorks = true; robot.stopCode = sucess;
        prepare(controller, directory);
        controller.m_tcpNames = QStringList{"ToolA", "ToolB"};
        controller.setSelectedTcp("ToolB");
        const QString path = directory + "/coordinate.json";
        QFile file(path);
        require(file.open(QIODevice::WriteOnly), "cannot create coordinate fixture");
        file.write(R"({"rz":6,"ry":5,"rx":4,"z":3,"y":2,"x":1,"tcp_name":"ToolA","tcp_offset":[10,0,0,0,0,0]})");
        file.close();
        QString result, tool, error, kind;
        int replies = 0;
        QObject::connect(&controller, &CollectionController::coordinatesImported,
            [&](const QString& values, const QString& type, const QString& name, const QString& failure) {
                kind = type;
                ++replies; result = values; tool = name; error = failure;
            });
        controller.chooseCoordinateFile();
        auto* dialog = qobject_cast<QFileDialog*>(controller.m_coordinateDialog.data());
        require(dialog && dialog->isVisible() && !controller.collectionBusy(), "file chooser blocked or started device work");
        dialog->selectFile(path);
        require(QMetaObject::invokeMethod(dialog, "accept"), "file chooser could not select JSON");
        waitFor([&] { return replies == 1; });
        require(error.isEmpty() && result == "1,2,3,4,5,6" && tool == "ToolA" && controller.selectedTcp() == tool && kind == "tcp" &&
                !controller.collectionBusy() && !controller.coordinatesImporting() && robot.lines == 0,
                "file selection failed to deliver coordinates or triggered robot motion");
        controller.importCoordinates(QUrl::fromLocalFile(directory + "/missing.json"));
        require(controller.coordinatesImporting() && controller.collectionBusy(), "import did not lock conflicting operations");
        waitFor([&] { return replies == 2; });
        require(!error.isEmpty() && !controller.collectionBusy() && robot.lines == 0, "failed import locked UI or moved robot");
        controller.m_collectionBusy = true;
        controller.importCoordinates(QUrl::fromLocalFile(path));
        require(replies == 3 && !error.isEmpty() && !controller.coordinatesImporting(), "busy controller accepted coordinate import");
        controller.m_collectionBusy = false;
        controller.importCoordinates(QUrl::fromLocalFile(path));
        waitFor([&] { return replies == 4 && controller.tcpPoseFresh(); });
        controller.moveImportedPose("flange");
        require(!controller.collectionBusy() && !robot.lines, "incorrect target type accepted");
        controller.m_importedPose.offset[0] = 30;
        controller.moveImportedPose("tcp");
        waitFor([&] { return !controller.collectionBusy(); });
        require(!robot.lines, "changed tool offset was not rechecked");
        controller.importCoordinates(QUrl::fromLocalFile(path));
        waitFor([&] { return replies == 5 && controller.tcpPoseFresh(); });
        controller.moveImportedPose("tcp");
        waitFor([&] { return !controller.collectionBusy(); });
        require(robot.lines == 1 && robot.pose[0] == -9, "TCP motion lost the matched tool");
        const auto capture = directory + "/capture_20261212_181422_028_8eb85acd_fused.json";
        QFile img(capture);
        require(img.open(QIODevice::WriteOnly), "cannot write flange fixture");
        img.write(R"({"x":22,"y":2,"z":3,"rx":4,"ry":5,"rz":6})");
        img.close();
        controller.importCoordinates(QUrl::fromLocalFile(capture));
        waitFor([&] { return replies == 6; });
        require(kind == "flange" && robot.lines == 1, "import of image pose moved the robot");
        controller.moveImportedPose("flange");
        waitFor([&] { return !controller.collectionBusy(); });
        require(robot.lines == 2 && robot.pose[0] == 22 && !controller.motionFault(),
                "flange target inherited the selected TCP offset");
        require(file.open(QIODevice::WriteOnly), "cannot change TCP fixture");
        file.write(R"({"rz":6,"ry":5,"rx":4,"z":3,"y":2,"x":1,"tcp_name":"ToolA","tcp_offset":[1,0,0,0,0,0]})");
        file.close();
        controller.importCoordinates(QUrl::fromLocalFile(path));
        waitFor([&] { return replies == 7; });
        require(!error.isEmpty() && result.isEmpty() && robot.lines == 2, "mismatched tool offset accepted");
    }
    static void verifyPreviewVisibility(const QString& output) {
        CollectionController controller;
        auto camera = std::make_shared<Camera>();
        controller.m_camera = camera;
        controller.m_cameraOpened = true;
        controller.m_outputDirectory = output;
        controller.m_exposureList = "5000,8500";
        controller.startPreview();
        waitFor([&] { return camera->previewReads > 0; });
        controller.setPreviewVisible(false);
        const int reads = camera->previewReads;
        controller.onPreviewTick(); // Even an already queued timeout must be harmless.
        require(camera->previewReads == reads && !controller.m_previewTimer->isActive() &&
                controller.previewActive() && controller.cameraOpened(), "hidden preview still reads camera or changes user state");
        controller.m_previewFrameCount = 1;
        camera->blockCapture = true;
        controller.capturePhoto();
        require(controller.collectionBusy(), "hidden preview prevented capture operation");
        waitFor([&] { return camera->captureEntered.load(); });
        controller.setPreviewVisible(true);
        controller.onPreviewTick();
        require(camera->previewReads == reads && !controller.m_previewTimer->isActive() && !camera->captureOverlapped,
                "page navigation resumed preview during exposure");
        controller.setPreviewVisible(false);
        camera->releaseCapture = true;
        waitFor([&] { return !controller.collectionBusy(); });
        require(controller.savedImageCount() == 1 && !controller.m_previewTimer->isActive(), "capture completion restarted hidden preview or failed to save");
        controller.setPreviewVisible(true);
        waitFor([&] { return camera->previewReads > reads; });
        controller.stopPreview();
        controller.setPreviewVisible(false);
        controller.setPreviewVisible(true);
        require(!controller.previewActive() && !controller.m_previewTimer->isActive(), "page navigation overrode user pause");
        controller.setPreviewVisible(false);
        controller.startPreview();
        require(controller.previewActive() && !controller.m_previewTimer->isActive(), "starting hidden preview enabled frame processing");
    }
    static void setAppPath(CollectionController& controller, const QString& path) {
        controller.m_appPath = path.toStdString();
    }
    static std::string appPath(const CollectionController& controller) { return controller.m_appPath; }
    static std::shared_ptr<AICamera> camera(CollectionController& controller) { return controller.m_camera; }
    static bool previewTimerActive(const CollectionController& controller) {
        return controller.m_previewTimer->isActive();
    }
    static void prepare(CollectionController& controller, const QString& output) {
        controller.m_camera = std::make_shared<Camera>();
        controller.m_cameraOpened = controller.m_previewActive = controller.m_robotConnected = true;
        controller.m_previewFrameCount = 1;
        controller.m_robotHandle = 42;
        controller.m_robotSpeedMmS = 37;
        controller.m_outputDirectory = output;
        controller.m_exposureList = "5000,8500";
    }
    static void enableTestCorrection(CollectionController& controller) {
        collection::UndistortionCalibration calibration;
        calibration.cameraMatrix = (cv::Mat_<double>(3, 3) << 30, 0, 16, 0, 30, 16, 0, 0, 1);
        calibration.distortion = cv::Mat::zeros(1, 5, CV_64F);
        calibration.calibratedSize = {32, 32};
        controller.m_undistortionMaps = std::make_shared<collection::UndistortionMaps>(calibration, cv::Size(32, 32), "");
    }
    static void verifyMetering() {
        using namespace metering;
        const MeteringState state{10000, 3, 500, 50000, 0, 9};
        for (int target : {-30, -27, 0, 13, 30}) {
            std::set<int> heights;
            int confirms = 0;
            const auto chosen = tune({state, state}, 490, 30, 30, [&](const char* stage, const Plan& p) {
                require(std::abs(p.z) <= 30, "height outside confirmed range");
                heights.insert(p.z);
                if (!std::strcmp(stage, "复拍验证")) ++confirms;
                Scores scores;
                for (int i = 0; i < 2; ++i)
                    scores[i] = {125, 1. - .005 * std::abs(p.z - target) - .001 * std::abs(p.pulse - 275) -
                                          .00001 * std::abs(p.camera[i].us - (i ? 20000 : 5000))};
                return scores;
            });
            for (int z = -30; z <= 30; z += 5)
                require(heights.count(z), "missing coarse level");
            require(heights.size() <= 21 && chosen.plan.z == target && confirms == 3,
                    "height refinement or validation failed");
            require(chosen.plan.pulse == 275 && chosen.plan.camera[0].us == 5000 &&
                        chosen.plan.camera[1].us == 20000 && chosen.plan.camera[0].gain == 1,
                    "shared light or independent cameras failed");
        }
        for (int connected : {0, 1, 2, 3}) {
            int detected = -1;
            try {
                detected = identifyLight({490, 490}, [&](int index, int us) {
                    const bool dim = (connected & (1 << index)) && us < 490;
                    const double mean = dim ? 42. : 132.;
                    return Scores{{Quality{mean}, Quality{mean - 4}}};
                });
            } catch (const std::runtime_error&) {
            }
            require(detected == (connected == 1 ? 0 : connected == 2 ? 1 : -1), "shared light identity error");
        }
        bool unstable = false;
        try {
            tune({state}, 0, 0, 0, [](const char* stage, const Plan& p) {
                require(!p.pulse && !p.z, "fixed scan changed Z or lighting");
                return Scores{{Quality{125, std::strcmp(stage, "复拍验证") ? .9 : .3}}};
            });
        } catch (const std::runtime_error& e) {
            unstable = std::string(e.what()).find("复拍") != std::string::npos;
        }
        require(unstable, "unstable trial accepted");
        const QRectF roi(.2, .2, .6, .6);
        QTemporaryDir temp;
        CollectionController c;
        prepare(c, temp.path());
        auto a = std::static_pointer_cast<Camera>(c.m_camera), b = std::make_shared<Camera>();
        c.m_camera2 = b;
        c.m_dualCameraMode = c.m_dualCameraReady = c.m_camera2Opened = c.m_camera1Healthy = c.m_camera2Healthy =
            true;
        c.m_cam2DeviceSerial = "DBTEST";
        c.m_previewVisible = false;
        c.m_appPath = temp.path().toStdString() + "/";
        QFile config(temp.filePath("config.yaml"));
        require(config.open(QIODevice::WriteOnly), "config setup failed");
        config.write(
            "%YAML:1.0\n---\nfusion_exposures_us: [4200, 5400]\ncamera2_fusion_exposures_us: [3100, 2200]\n");
        config.close();
        cv::Mat frame(96, 120, CV_8U);
        cv::randu(frame, 65, 185);
        a->setPreviewFrame(frame);
        b->setPreviewFrame(frame);
        c.m_camDeviceSerial = "DBTEST1";
        c.startMetering(-1, 0, 0, false, roi, roi);
        waitFor([&] { return !c.collectionBusy(); });
        require(c.statusMessage().contains("未检测到") && a->pulse == 490 && b->pulse == 490 && !robot.lines,
                "ambiguous light response must restore both outputs");
        a->writes = b->writes = 0;
        c.startMetering(2, 30, 30, false, roi, roi);
        require(!c.collectionBusy() && !robot.lines, "unapproved motion accepted");
        c.startMetering(2, 0, 0, false, roi, roi);
        waitFor([&] { return c.metering().value("review").toBool(); });
        require(!a->writes && b->writes && !robot.lines && !c.savedImageCount(),
                "wrong light, motion or photo count");
        c.cancelCollectionOperation();
        waitFor([&] { return !c.collectionBusy(); });
        require(b->pulse == 490 && a->meter.gain == 3 && b->meter.exposure == 10000,
                "cancel did not restore devices");
        c.startMetering(2, 0, 0, false, roi, roi);
        waitFor([&] { return c.metering().value("review").toBool(); });
        c.acceptMetering(true);
        waitFor([&] { return !c.collectionBusy(); });
        require(config.open(QIODevice::ReadOnly), "saved config missing");
        const auto file = config.readAll();
        require(file.contains("fusion_exposures_us: [4200, 5400]") &&
                    file.contains("camera2_fusion_exposures_us: [3100, 2200]") && file.contains("DBTEST") &&
                    file.contains("camera_gain: 1") && file.contains("camera2_gain: 1"),
                "incorrect metering save");
        config.close();
        b->setPreviewFrame(cv::Mat::zeros(96, 120, CV_8U));
        c.startMetering(0, 30, 30, true, roi, roi);
        waitFor([&] { return !c.collectionBusy(); });
        require(robot.lines == 0 && !c.motionFault() && c.statusMessage().contains("细节"),
                "bad baseline allowed travel");
        b->setPreviewFrame(frame);
        robot.failLine = false;
        robot.stopWorks = true;
        robot.stopCode = sucess;
        const auto origin = robot.pose;
        c.startMetering(0, 0, 5, true, roi, roi);
        waitFor([&] { return robot.lines > 0; });
        c.cancelCollectionOperation();
        waitFor([&] { return !c.collectionBusy() || c.motionFault(); });
        require(robot.lines == 1 && robot.stops && robot.pose[2] == origin[2] + 5 && robot.lastSpeed == 10 &&
                    robot.pose[0] == origin[0] && robot.pose[1] == origin[1] && !c.motionFault(),
                "scan cancelled but drifted or continued");
    }
    static void verifyCaptureShutdown(const QString& output, bool duringExposure) {
        auto controller = std::make_unique<CollectionController>();
        auto camera = std::make_shared<Camera>();
        controller->m_camera = camera;
        controller->m_cameraOpened = true;
        controller->m_outputDirectory = output;
        controller->m_exposureList = "5000,8500";
        camera->blockCapture = duringExposure;
        camera->previewFrame = cv::Mat(8, 8, CV_8UC3, cv::Scalar(4, 5, 6));
        controller->startPreview();
        waitFor([&] { return controller->m_previewFrameCount > 0; });
        controller->capturePhoto();
        if (duringExposure) {
            waitFor([&] { return camera->captureEntered.load(); });
            camera->releaseCapture = true;
        } else {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (!camera->exposureRangeRead && std::chrono::steady_clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            require(camera->exposureRangeRead, "capture worker did not reach exposure validation");
        }
        // Simulate destruction after the GUI stops dispatching queued events.
        controller.reset();
        if (!duringExposure)
            require(!camera->captureEntered, "capture started during shutdown without pausing preview");
    }
    static void tools(CollectionController& controller) {
        controller.m_tcpNames = QStringList{"ToolA", "ToolB"};
    }
    static void verifyCameraTcp(const QString& root) {
        QTemporaryDir param;
        require(param.isValid(), "camera TCP fixture directory");
        const auto stereo = param.filePath("stereo_result.yaml");
        const auto mono = param.filePath("hand_eye_result.yaml");
        cv::Mat left = (cv::Mat_<double>(4,4) << 0,-1,0,0.010, 1,0,0,0.020, 0,0,1,0.030, 0,0,0,1);
        cv::Mat right = left.clone();
        right.at<double>(1,3) += 0.030;
        cv::Mat baseline = cv::Mat::eye(4,4,CV_64F);
        baseline.at<double>(0,3) = -0.030;
        auto writeStereo = [&](int passed) {
            cv::FileStorage fs(stereo.toStdString(), cv::FileStorage::WRITE);
            fs << "mode" << "eye_in_hand_stereo" << "passed" << passed << "translation_unit" << "m"
               << "transform_convention" << "T_A_from_B maps B to A"
               << "left" << "{" << "serial" << "SN1" << "}" << "right" << "{" << "serial" << "SN2" << "}"
               << "T_flange_from_left" << left << "T_flange_from_right" << right << "T_right_from_left" << baseline;
        };
        CollectionController c;
        prepare(c, root);
        tools(c);
        c.m_paramPath = param.path().toStdString() + "/";
        c.m_handEyePath = mono;
        c.m_camDeviceSerial = "SN2";
        c.m_cam2DeviceSerial = "SN1";
        c.m_dualCameraMode = c.m_camera2Opened = true;
        c.m_camera2 = std::make_shared<Camera>();
        c.m_previewActive = false;
        auto noCamera = [&] {
            c.reloadCameraTcps();
            require(c.tcpNames() == c.m_tcpNames, "invalid extrinsics exposed a virtual tool");
        };
        noCamera();
        writeStereo(0);
        noCamera();
        baseline.at<double>(0,3) *= -1;
        writeStereo(1);
        noCamera();
        baseline.at<double>(0,3) *= -1;
        writeStereo(1);
        c.reloadCameraTcps();
        const QString cam1 = "相机 1 · 右目", cam2 = "相机 2 · 左目";
        require(c.tcpNames() == QStringList{"ToolA", "ToolB", cam1, cam2}, "stereo tools did not follow serials");
        robot.pose = {100,200,300,0,0,90};
        c.setSelectedTcp(cam2);
        waitFor([&] { return c.tcpPoseFresh(); });
        const auto pose = c.tcpDisplayPoseValues();
        require(c.cameraTcpSelected() && pose.size() == 6 && std::abs(pose[0].toDouble()-80)<1e-8 &&
                std::abs(pose[1].toDouble()-210)<1e-8 && std::abs(pose[2].toDouble()-330)<1e-8 &&
                std::abs(std::abs(pose[5].toDouble())-180)<1e-6, "wrong transform order, units or orientation");
        c.setOrientationMode("euler");
        c.copyCurrentTcpCoordinates("euler");
        require(std::abs(QApplication::clipboard()->text().split(',').first().toDouble()-80)<1e-8, "camera copy failed");
        c.setSelectedTcp(cam1);
        require(!c.tcpPoseValid(), "old optical centre survived tool change");
        waitFor([&] { return c.tcpPoseFresh(); });
        require(std::abs(c.tcpDisplayPoseValues()[0].toDouble()-50)<1e-8, "right camera offset incorrect");
        c.moveTcpToDisplay("1,2,3,0,0,0", "axis");
        require(!c.collectionBusy() && !c.beginTcpJog(0,1,"axis") && !c.jogActive(), "virtual camera dispatched motion");
        {
            std::lock_guard<std::mutex> lock(c.robotSession()->mutex);
            robot.pose[0] += 1;
        }
        c.saveTcpPose("camera-test");
        waitFor([&] { return !c.collectionBusy(); });
        QDirIterator saved(root, {"tcp_*_camera-test.json"}, QDir::Files, QDirIterator::Subdirectories);
        require(saved.hasNext() && c.savedPoseCount() == 1, "camera save failed");
        QFile f(saved.next());
        require(f.open(QIODevice::ReadOnly), "camera record unreadable");
        const auto json = QJsonDocument::fromJson(f.readAll()).object();
        require(json["camera_serial"] == "SN2" && json["tcp_name"] == cam1 &&
                std::abs(json["x"].toDouble()-51)<1e-8 && std::abs(json["tcp_offset"].toArray()[1].toDouble()-50)<1e-8,
                "camera save missed current sample, serial or flange offset");
        collection::CoordinateRecord record;
        require(!collection::loadCoordinateRecord(f.fileName(), record).isEmpty() && record.kind.isEmpty(),
                "camera JSON accepted as motion target");
        robot.createWorks = true;
        c.refreshTcpTools();
        waitFor([&] { return !c.collectionBusy() && c.tcpPoseFresh(); });
        require(c.selectedTcp() == cam1 && c.cameraTcpSelected(), "refresh failed without real SDK tools");
        robot.invalidPose = true;
        waitFor([&] { return !c.tcpPoseValid(); });
        c.saveTcpPose("invalid");
        waitFor([&] { return !c.collectionBusy(); });
        require(c.savedPoseCount() == 1, "invalid flange sample saved");
        c.closeCamera();
        require(c.selectedTcp().isEmpty() && c.tcpNames().isEmpty() && !c.tcpPoseValid(), "camera disconnected with stale tool");
        require(QFile::remove(stereo), "cannot remove stereo fixture");
        c.m_cameraOpened = true;
        {
            cv::FileStorage fs(mono.toStdString(), cv::FileStorage::WRITE);
            fs << "camera_serial" << "SN1" << "T_flange_camera" << left;
        }
        noCamera();
        c.m_camDeviceSerial = "SN1";
        c.reloadCameraTcps();
        require(c.tcpNames() == QStringList{"相机 1 · 光心"}, "mono hand-eye tool not loaded");
        left.at<double>(0,1) = 1;
        {
            cv::FileStorage fs(mono.toStdString(), cv::FileStorage::WRITE);
            fs << "camera_serial" << "SN1" << "T_flange_camera" << left;
        }
        noCamera();
        require(!robot.toolReads && !robot.lines && !robot.jointMoves && !robot.unexpected, "camera used real tool/motion calls");
    }
    static void verifyDualCameraWorkflow(const QString& root) {
        const QString paramDir = QDir(root).filePath("dual-param");
        require(QDir().mkpath(paramDir), "cannot create dual param directory");
        auto writeCal = [&](const QString& filename, double fx) {
            cv::FileStorage fs(QDir(paramDir).filePath(filename).toStdString(), cv::FileStorage::WRITE);
            fs << "camera_matrix" << (cv::Mat_<double>(3, 3) << fx, 0, 16, 0, fx, 16, 0, 0, 1);
            fs << "distortion_coefficients" << cv::Mat::zeros(1, 5, CV_64F);
            fs << "image_width" << 32 << "image_height" << 32;
        };
        // 1. Legacy hand_eye_result.yaml fallback for camera 1 + independent cam2_hand_eye_result.yaml
        writeCal("hand_eye_result.yaml", 30.0);
        writeCal("cam2_hand_eye_result.yaml", 25.0);
        {
            CollectionController legacyController;
            legacyController.m_paramPath = paramDir.toStdString() + "/";
            legacyController.initializeCollection();
            require(legacyController.undistortionReady() && legacyController.undistortion2Ready() &&
                    legacyController.handEyePath().endsWith("hand_eye_result.yaml") &&
                    legacyController.handEyePath2().endsWith("cam2_hand_eye_result.yaml"),
                    "legacy cam1 fallback or cam2 calibration load failed");
        }
        // 2. Distinguished cam1_hand_eye_result.yaml takes precedence over hand_eye_result.yaml
        writeCal("cam1_hand_eye_result.yaml", 32.0);
        CameraImageProvider provider;
        CollectionController controller;
        controller.m_imageProvider = &provider;
        controller.m_paramPath = paramDir.toStdString() + "/";
        controller.m_exposureList = "5000,8500";
        controller.m_exposure2List = "6000,9500";
        controller.initializeCollection();
        // initializeCollection installs the user's Pictures path. Keep mock captures in this test's temporary directory.
        controller.m_outputDirectory = QDir(root).filePath("dual-output");
        require(controller.handEyePath().endsWith("cam1_hand_eye_result.yaml") &&
                controller.handEyePath2().endsWith("cam2_hand_eye_result.yaml") &&
                controller.undistortionReady() && controller.undistortion2Ready(),
                "distinguished cam1/cam2 calibration files not loaded");

        auto cam1 = std::make_shared<Camera>();
        auto cam2 = std::make_shared<Camera>();
        cam1->previewFrame = cv::Mat(32, 32, CV_8UC3, cv::Scalar(10, 20, 30));
        cam2->previewFrame = cv::Mat(32, 32, CV_8UC3, cv::Scalar(40, 50, 60));
        controller.setDualCameraMode(true);
        controller.m_camera = cam1;
        controller.m_camera2 = cam2;
        controller.m_camActualWidth = controller.m_camActualHeight = 32;
        controller.m_cam2ActualWidth = controller.m_cam2ActualHeight = 32;
        controller.m_cameraOpened = controller.m_camera2Opened = true;
        controller.toggleUndistortion();
        require(controller.undistortionEnabled() && !controller.undistortion2Enabled(),
                "toggling cam1 undistortion affected cam2");
        controller.toggleUndistortion2();
        require(controller.undistortionEnabled() && controller.undistortion2Enabled(),
                "cam2 undistortion could not enable independently");

        controller.startPreview();
        waitFor([&] { return controller.dualCameraReady(); });
        require(controller.activePreviewCamera() == 1 && controller.camera1Healthy() && controller.camera2Healthy(),
                "dual preview did not verify both channels while showing cam1");
        require(provider.requestImage({}, nullptr, {}).pixelColor(0, 0) == QColor(30, 20, 10),
                "initial dual preview did not display cam1");

        // Switch preview to cam2 and back
        controller.togglePreviewCamera();
        require(controller.activePreviewCamera() == 2, "togglePreviewCamera did not switch to cam2");
        waitFor([&] {
            return provider.requestImage({}, nullptr, {}).pixelColor(0, 0) == QColor(60, 50, 40);
        });
        controller.setActivePreviewCamera(1);
        require(controller.activePreviewCamera() == 1, "setActivePreviewCamera did not switch back to cam1");

        // Pausing preview must disable dualCameraReady and block capture
        controller.stopPreview();
        require(!controller.dualCameraReady(), "stopPreview left dualCameraReady enabled");
        controller.capturePhoto();
        require(!controller.collectionBusy() && controller.savedImageCount() == 0,
                "paused dual preview allowed capture");
        controller.startPreview();
        waitFor([&] { return controller.dualCameraReady(); });

        // Single-shot dual capture
        controller.capturePhoto();
        waitFor([&] { return !controller.collectionBusy(); });
        const auto stereo = QFileInfo(controller.lastCapturePath()).dir();
        const auto checkPair = [&](const QString& point, bool raw) {
            const auto id = QFileInfo(controller.lastCapturePath()).completeBaseName().chopped(2);
            return id.endsWith(point) && controller.lastCapturePath() == stereo.filePath(id + "_L.jpg") &&
                   controller.lastCapturePath2() == stereo.filePath(id + "_R.jpg") &&
                   stereo.exists(id + ".json") && stereo.exists("pair.json") &&
                   stereo.exists("raw/" + id + "_L.jpg") == raw && stereo.exists("raw/" + id + "_R.jpg") == raw;
        };
        require(controller.savedGroupCount() == 1 && controller.savedImageCount() == 2 &&
                checkPair({}, false) && !stereo.exists("raw"), "dual single-shot did not save only corrected outputs");

        // Dual configured-point capture must NOT double-count on completion
        const QString pointsFile = QDir(paramDir).filePath("move_tcp_points.json");
        QFile pf(pointsFile);
        require(pf.open(QIODevice::WriteOnly), "cannot create dual move_tcp_points.json");
        pf.write(R"({"p1":{"x":1,"y":0,"z":0,"rx":0,"ry":0,"rz":0},"p2":{"x":0,"y":1,"z":0,"rx":0,"ry":0,"rz":0}})");
        pf.close();
        controller.m_robotHandle = 42;
        controller.m_robotConnected = true;
        controller.m_robotSpeedMmS = 50;
        controller.captureConfiguredPoints(true, controller.configuredPointSummary()["revision"].toString());
        waitFor([&] { return !controller.collectionBusy(); }, 20000);
        require(!controller.motionFault() && controller.savedGroupCount() == 3 &&
                controller.savedImageCount() == 6 &&
                controller.statusMessage().contains("双相机按配置采图完成 · 已保存 2/2"),
                "dual configured capture double-counted or lost completion status");

        require(checkPair("_P02", true), "configured pair missing label, originals or flange");
        controller.capturePhoto(true);
        waitFor([&] { return !controller.collectionBusy(); });
        require(controller.savedGroupCount() == 4 && checkPair({}, true), "dual single-shot ignored RAW option");

        controller.captureNinePoints(1, 1, controller.ninePointDefaultYawOffsets(), true);
        waitFor([&] { return !controller.collectionBusy(); }, 35000);
        require(controller.savedGroupCount() == 13 && controller.savedImageCount() == 26 &&
                checkPair("_P09", true) && stereo.entryList({"*_L.jpg"}, QDir::Files).size() == 13 &&
                stereo.entryList({"*_R.jpg"}, QDir::Files).size() == 13 &&
                stereo.entryList({"*.json"}, QDir::Files).size() == 14,
                "dual nine-point capture lost a pair, point label or RAW option");

        // Simulated cam2 failure on active cam2 preview marks cam2 unhealthy and clears ready state
        controller.setActivePreviewCamera(2);
        waitFor([&] {
            return provider.requestImage({}, nullptr, {}).pixelColor(0, 0) == QColor(60, 50, 40);
        });
        cam2->setPreviewFrame(cv::Mat());
        waitFor([&] { return !controller.camera2Healthy() && !controller.dualCameraReady(); }, 8000);
        require(controller.camera1Healthy() && !controller.camera2Healthy() && !controller.dualCameraReady(),
                "cam2 stream drop did not revoke dual readiness");
    }
    static void verifyConfiguredCapture(const QString& root) {
        CollectionController controller;
        const auto output = QDir(root).filePath("configured-output");
        prepare(controller, output);
        controller.m_paramPath = root.toStdString();
        const auto path = QDir(root).filePath("move_tcp_points.json");
        auto write = [&](const QByteArray& json) {
            QFile file(path);
            require(file.open(QIODevice::WriteOnly) && file.write(json) == json.size(), "cannot write configured point file");
        };
        require(controller.configuredPointSummary()["error"].toString().contains("move_tcp_points.json"),
                "missing point file did not report its name");
        write(R"({
            "p8":{"x":0,"y":0,"z":0,"rx":0,"ry":0,"rz":15}，
            "p9":{"x":10,"y":0,"z":0,"rx":0,"ry":0,"rz":0}
        })");
        const auto error = controller.configuredPointSummary()["error"].toString();
        require(error.contains("第 2 行") && error.contains("中文逗号"),
                "full-width comma missing its row and correction hint");
        write(R"({"p1":{"x":1,"y":0,"z":0,"rx":0,"ry":0}})");
        QVariantMap refreshed;
        QObject::connect(&controller, &CollectionController::configuredPreviewChanged,
                         [&](const QVariantMap& plan) { refreshed = plan; });
        controller.captureConfiguredPoints(false, "old");
        require(!refreshed["error"].toString().isEmpty() && !controller.collectionBusy() && robot.lines == 0 && controller.statusMessage().contains("p1 缺少有效的 rz"),
                "malformed point allowed motion or lost the field diagnostic");
        write(R"({"p1":{"x":3,"y":0,"z":0,"rx":20,"ry":20,"rz":0}})");
        controller.captureConfiguredPoints(false, controller.configuredPointSummary()["revision"].toString());
        waitFor([&] { return !controller.collectionBusy(); });
        require(robot.lines == 0 && controller.statusMessage().contains("p1：组合旋转"),
                "out-of-range rotation reached dispatch or lost the point diagnostic");
        QByteArray many = "{";
        for (int i = 1; i <= 12; ++i) {
            if (i != 1) many += ',';
            many += QString(R"("p%1":{"x":0,"y":0,"z":%2,"rx":0,"ry":0,"rz":1})")
                .arg(i).arg(i == 12 ? 0.125 : 0).toUtf8();
        }
        write(many + '}');
        const auto full = controller.configuredPointSummary();
        require(full["points"].toList().size() == 12 && full["axes"].toList() == QVariantList{2,5} &&
                full["points"].toList().last().toMap()["offsets"].toList().at(2).toDouble() == 0.125,
                "late nonzero axis was hidden from the preview");
        write(R"({"p1":{"x":30,"y":0,"z":0,"rx":0,"ry":0,"rz":0}})");
        const auto first = controller.configuredPointSummary();
        require(first["count"].toInt() == 1 && first["axes"].toList() == QVariantList{0},
                "configuration count or active axes incorrect");
        write(R"({"p1":{"x":31,"y":0,"z":0,"rx":0,"ry":0,"rz":0}})");
        controller.captureConfiguredPoints(false, first["revision"].toString());
        require(!controller.collectionBusy() && robot.lines == 0 &&
                refreshed["points"].toList().first().toMap()["offsets"].toList().first() == 31 &&
                controller.statusMessage().contains("未下发运动"), "same-size edit did not block motion and refresh");
        write(R"({"p10":{"x":-4,"y":6,"z":-2,"rx":0,"ry":0,"rz":8},
                  "p2":{"x":3,"y":-4,"z":5,"rx":2,"ry":-3,"rz":4}})");
        const auto baseline = robot.pose;
        const auto camera = std::static_pointer_cast<Camera>(controller.m_camera);
        camera->blockCapture = true;
        controller.captureConfiguredPoints(false, refreshed["revision"].toString());
        const auto rows = refreshed["points"].toList();
        require(!controller.collectionBusy() && robot.lines == 0 && rows.size() == 2 &&
                rows[0].toMap()["number"].toInt() == 2 && rows[1].toMap()["number"].toInt() == 10 &&
                rows[0].toMap()["offsets"].toList() == QVariantList{3,-4,5,2,-3,4} &&
                refreshed["axes"].toList() == QVariantList{0,1,2,3,4,5}, "changed six-axis plan was not previewed in motion order");
        controller.captureConfiguredPoints(false, refreshed["revision"].toString());
        write(R"({"p99":{"x":1,"y":0,"z":0,"rx":0,"ry":0,"rz":0}})");
        waitFor([&] { return camera->captureEntered || !controller.collectionBusy(); });
        const bool startedAtP2 = camera->captureEntered && robot.lines == 1 &&
            robot.pose[0] == 103 && robot.pose[2] == 305 && controller.savedImageCount() == 0;
        camera->releaseCapture = true;
        require(startedAtP2, "configuration did not visit p2 before p10 or advanced while capture was pending");
        waitFor([&] { return !controller.collectionBusy(); }, 12000);
        require(!controller.motionFault() && controller.savedImageCount() == 2 &&
                robot.lines == 3 && robot.pose == baseline && robot.lastSpeed == 37,
                "configured run did not finish at the baseline with both saved points");
        QStringList records;
        QDirIterator files(output, {"capture_*_fused.json"}, QDir::Files, QDirIterator::Subdirectories);
        while (files.hasNext()) records << files.next();
        records.sort();
        require(records.size() == 2 && records[0].endsWith("_P02_fused.json") &&
                records[1].endsWith("_P10_fused.json") &&
                records[0].chopped(QString("_P02_fused.json").size()) == records[1].chopped(QString("_P10_fused.json").size()),
                "configured captures did not share a run timestamp and preserve point labels");
        const std::array<collection::FlangePose, 2> expected{{
            {103,196,305,182,-3,4}, {96,206,298,180,0,8}}};
        for (int index = 0; index < records.size(); ++index) {
            QFile file(records[index]);
            require(file.open(QIODevice::ReadOnly), "cannot read configured pose");
            const auto object = QJsonDocument::fromJson(file.readAll()).object();
            const collection::FlangePose actual{object["x"].toDouble(), object["y"].toDouble(), object["z"].toDouble(),
                                                object["rx"].toDouble(), object["ry"].toDouble(), object["rz"].toDouble()};
            const auto target = collection::tcpPoseFromDisplay(expected[index], collection::TeachOrientation::EulerZYX);
            require(collection::flangeAtTarget(actual, target, 0.001), "configured offset was accumulated or mapped to the wrong axis");
        }
    }
    static void verifySessionGates() {
        CollectionController::RobotSession session(42);
        std::atomic<bool> cancelled{true};
        require(!session.acquire(cancelled).owns_lock(), "cancelled session acquired free SDK mutex");
        cancelled = false;
        session.closing = true;
        require(!session.acquire(cancelled).owns_lock(), "closing session acquired free SDK mutex");
        session.closing = false;
        require(session.acquire(cancelled).owns_lock(), "healthy session could not acquire SDK mutex");
    }
};

extern "C" CRresult cr_get_robotMode(RobotHandle, RobotModes* mode) {
    *mode = robot.moving ? SDK_Moving : static_cast<RobotModes>(robot.mode.load());
    return sucess;
}
extern "C" CRresult cr_get_robotMoveStatus(RobotHandle, BOOL* moving) {
    *moving = robot.moving;
    return robot.statusFails ? sdkError : sucess;
}
extern "C" CRresult cr_get_AssignTCP_Pose(RobotHandle, double* tool, double* pose) {
    ++robot.activeReads;
    if (tool[0] != 0) ++robot.toolReads;
    const int delay = robot.readDelayMs;
    if (delay) std::this_thread::sleep_for(std::chrono::milliseconds(delay));
    std::copy(robot.pose.begin(), robot.pose.end(), pose);
    pose[0] += tool[0];
    if (robot.invalidPose) pose[1] = std::numeric_limits<double>::quiet_NaN();
    --robot.activeReads;
    return robot.poseReadFails ? sdkError : sucess;
}
extern "C" CRresult cr_get_jointActualPos(RobotHandle, double* joints) {
    std::copy(robot.joints.begin(), robot.joints.end(), joints); return sucess;
}
extern "C" CRresult cr_kineInverse(RobotHandle, double*, double*, double* joints) {
    std::fill_n(joints, ROB_AXIS_NUM, 0); return sucess;
}
extern "C" CRresult cr_move_line(RobotHandle, PointControlPara command, BOOL) {
    robot.lastSpeed = command.speed[0];
    ++robot.lines;
    if (robot.failLine || (robot.acceptLines >= 0 && robot.lines > robot.acceptLines)) {
        robot.moving = true; return sdkError;
    }
    std::copy_n(command.pose, ROB_AXIS_NUM, robot.pose.begin());
    robot.pose[0] -= command.tcpID < 0 ? command.tcpOffset[0] : 0;
    return sucess;
}
extern "C" CRresult cr_moveControl(RobotHandle, MoveType type) {
    require(type == DecStop, "SDK motion must use deceleration stop");
    ++robot.stops;
    if (robot.stopWorks) robot.moving = false;
    return robot.stopCode;
}
extern "C" CRresult cr_destroy_robot(RobotHandle) { if (robot.activeReads) ++robot.destroyDuringRead; ++robot.destroys; return robot.destroyCode; }
extern "C" CRresult cr_create_robot(RobotHandle* handle, const char*, int, const char*) {
    ++robot.creates;
    if (!robot.createWorks) { ++robot.unexpected; return sdkError; }
    *handle = 42;
    return sucess;
}
extern "C" CRresult cr_FaultReset(RobotHandle) { ++robot.resets; return sucess; }
extern "C" CRresult cr_poweron(RobotHandle) { ++robot.powers; if (robot.powerFails) return sdkError; robot.mode = JointIdle; return sucess; }
extern "C" CRresult cr_enable(RobotHandle) { ++robot.enables; robot.mode = ProgramStop; return sucess; }
extern "C" CRresult cr_kineForward(RobotHandle, double*, double*) { ++robot.unexpected; return sdkError; }
extern "C" CRresult cr_move_joint(RobotHandle, PointControlPara cmd, BOOL block) {
    if (!robot.allowJointMove || block || cmd.coordinateType != jointCoordinate) {
        ++robot.unexpected; return sdkError;
    }
    std::copy_n(cmd.jointpos, ROB_AXIS_NUM, robot.joints.begin());
    ++robot.jointMoves;
    return sucess;
}
extern "C" CRresult cr_move_pointControlPara_transfer(RobotHandle, PointControlParaSimple, PointControlPara*) {
    ++robot.unexpected; return sdkError;
}
extern "C" CRresult cr_get_allTCPmsg(RobotHandle, TCPMsg*, int* count) {
    if (!robot.createWorks) { ++robot.unexpected; return sdkError; }
    *count = 0;
    return sucess;
}
extern "C" CRresult cr_get_currentTCPmsg(RobotHandle, TCPMsg*) { ++robot.unexpected; return sdkError; }
extern "C" CRresult cr_cfg_tcp_accord_name_get(RobotHandle, char* name, TCPMsg* tcp) {
    *tcp = {};
    std::strncpy(tcp->tcpName, name, sizeof(tcp->tcpName) - 1);
    tcp->tcpOffset[0] = std::strcmp(name, "ToolA") == 0 ? 10 : 20;
    return sucess;
}
extern "C" CRresult cr_cfg_safety_joint_limit_get(RobotHandle, SafetyLimitsMode mode, int, SafetyLimitsJointAngle* limit) {
    if (mode != mode_Normal) { ++robot.unexpected; return sdkError; }
    limit->maxJointSpeed = 180;
    limit->minJointPosition = -360;
    limit->maxJointPosition = 360;
    return sucess;
}

int main(int argc, char** argv) {
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    app.setQuitOnLastWindowClosed(false);
    try {
        if (app.arguments().contains(QStringLiteral("--metering"))) {
            CollectionControllerTestAccess::verifyMetering();
            return 0;
        }
        if (app.arguments().contains(QStringLiteral("--capture-shutdown"))) {
            QTemporaryDir output;
            require(output.isValid(), "temporary output directory failed");
            std::cout << "Shutdown before preview pause" << std::endl;
            CollectionControllerTestAccess::verifyCaptureShutdown(output.path(), false);
            std::cout << "Shutdown while returning from exposure" << std::endl;
            CollectionControllerTestAccess::verifyCaptureShutdown(output.path(), true);
            return 0;
        }
        CollectionControllerTestAccess::verifySessionGates();
        testCollectionSettings();
        QTemporaryDir temp;
        require(temp.isValid(), "temporary output directory failed");
        QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
        CollectionControllerTestAccess::verifyTeachPreferences();
        CollectionControllerTestAccess::verifyCoordinateImport(temp.path());
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.stopWorks = true; robot.stopCode = sucess;
        CollectionControllerTestAccess::verifyCameraTcp(temp.path());
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.stopWorks = true; robot.stopCode = sucess;
        CollectionControllerTestAccess::verifyJointWorkflow(temp.path());
        waitFor([&] { return robot.destroys == 1; });
        robot.reset();
        CollectionControllerTestAccess::verifyResponsivePreview(temp.path());
        CollectionControllerTestAccess::verifyPreviewVisibility(temp.path());
        robot.reset(); robot.failLine = false; robot.stopWorks = true; robot.stopCode = sucess;
        CollectionControllerTestAccess::verifyDualCameraWorkflow(temp.path());
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.failLine = false;
        CollectionControllerTestAccess::verifyConfiguredCapture(temp.path());
        waitFor([&] { return robot.destroys == 1; });
        robot.reset();
        {
            CameraImageProvider provider;
            QImage source(64, 48, QImage::Format_RGB888);
            source.fill(Qt::red);
            provider.setImage(source);
            source.fill(Qt::blue);
            auto frame = provider.requestImage({}, nullptr, {});
            provider.setImage(source);
            require(frame.pixelColor(0, 0) == QColor(Qt::red), "provider replaced a frame still held by QML");
            frame.fill(Qt::green);
            require(provider.requestImage({}, nullptr, {}).pixelColor(0, 0) == QColor(Qt::blue), "consumer modified provider's shared image");
        }
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            robot.stopCode = robotmode_error; // SDK v2.50d: current mode cannot perform the operation (17).
            controller.captureNinePoints(10, 10, controller.ninePointDefaultYawOffsets());
            waitFor([&] { return controller.motionFault(); });
            require(controller.collectionBusy() && robot.moving && controller.savedImageCount() == 0,
                    "stop failure unlocked controller or continued collecting");
            require(controller.statusMessage().contains("错误码 17"), "stop mode error diagnostic was lost");
            const auto lines = robot.lines.load();
            controller.disconnectRobot(); controller.closeCamera(); controller.connectRobot();
            controller.capturePhoto(); controller.captureNinePoints(10, 10, controller.ninePointDefaultYawOffsets()); controller.moveTcpToDisplay("100,200,300,180,0,0", "axis");
            require(controller.robotConnected() && controller.cameraOpened() && robot.destroys == 0 &&
                    robot.lines == lines && robot.unexpected == 0, "fault lock allowed device teardown or new operation");
            const auto stops = robot.stops.load();
            controller.cancelCollectionOperation();
            controller.cancelCollectionOperation();
            waitFor([&] { return controller.ninePointProgress().contains("操作已锁定") && robot.stops > stops; });
            require(controller.collectionBusy() && controller.motionFault() && robot.stops == stops + 1,
                    "failed retry unlocked controller or sent duplicate stop");
            robot.moving = false; robot.statusFails = true;
            controller.cancelCollectionOperation();
            waitFor([&] { return controller.ninePointProgress().contains("无法确认机器人运动状态"); });
            require(controller.collectionBusy() && controller.motionFault(), "unknown status unlocked controller");
            robot.statusFails = false;
            controller.cancelCollectionOperation();
            waitFor([&] { return !controller.collectionBusy(); });
            require(!controller.motionFault() && controller.statusMessage().contains("已独立确认机器人停止"),
                    "independently verified stop did not clear fault");
            controller.disconnectRobot();
            waitFor([&] { return !controller.robotConnected(); });
            require(!controller.robotConnected() && robot.destroys == 1, "confirmed stop did not permit disconnect");
        }
        robot.reset(); robot.stopCode = sucess;
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            controller.captureNinePoints(10, 10, controller.ninePointDefaultYawOffsets());
            waitFor([&] { return controller.motionFault(); });
            require(controller.collectionBusy() && robot.moving, "successful stop return unlocked a moving robot");
            // Even direct destruction must not destroy an unconfirmed robot handle.
        }
        require(robot.destroys == 0 && robot.moving, "destructor destroyed robot after unconfirmed stop");
        robot.reset(); robot.stopWorks = true; robot.stopCode = sucess; robot.failLine = false;
        {
            CollectionController controller;
            const QString batchOutput = temp.path() + "/nine-point";
            CollectionControllerTestAccess::prepare(controller, batchOutput);
            CollectionControllerTestAccess::enableTestCorrection(controller);
            for (QVariant invalid : {QVariant(), QVariant(true), QVariant("bad"), QVariant(20.01),
                                     QVariant(0.001), QVariant(std::numeric_limits<double>::quiet_NaN()),
                                     QVariant(std::numeric_limits<double>::infinity())}) {
                auto angles = controller.ninePointDefaultYawOffsets(); angles[4] = invalid;
                controller.captureNinePoints(0.1, 0.1, angles);
                require(!controller.collectionBusy() && robot.lines == 0, "invalid angle started robot collection");
            }
            auto incompleteAngles = controller.ninePointDefaultYawOffsets(); incompleteAngles.removeLast();
            controller.captureNinePoints(0.1, 0.1, incompleteAngles);
            require(!controller.collectionBusy() && robot.lines == 0, "incomplete angle list started collection");
            const collection::NinePointAngles yaw{1.25, 2.5, -3.75, -10, 0.1, 10, 7.5, -15, 0.01};
            QVariantList angles;
            for (double value : yaw) angles << value;
            const QString configDir = temp.path() + "/nine-point-config";
            require(QDir().mkpath(configDir), "cannot create nine-point config directory");
            CollectionControllerTestAccess::setAppPath(controller, configDir + "/");
            controller.captureNinePoints(0.1, 0.1, angles);
            angles[0] = -18; // The running worker must retain its immutable snapshot.
            waitFor([&] { return !controller.collectionBusy(); }, 40000);
            require(!controller.motionFault() && controller.savedImageCount() == 9 && robot.lines == 10 &&
                    robot.pose == std::array<double, 6>{100,200,300,180,0,0}, "normal small-offset batch did not finish and unlock");
            {
                cv::FileStorage config(CollectionControllerTestAccess::appPath(controller) + "config.yaml", cv::FileStorage::READ);
                const auto loaded = config_resolver::resolveCollectionConfig(config);
                require(loaded.nine_point_offset_x_mm == 0.1 && loaded.nine_point_offset_y_mm == 0.1 &&
                        loaded.nine_point_yaw_deg.size() == yaw.size(), "nine-point plan was not written at capture start");
                for (size_t point = 0; point < yaw.size(); ++point)
                    require(std::abs(loaded.nine_point_yaw_deg[point] - yaw[point]) < 1e-6,
                            "capture start wrote a later angle edit instead of the running plan");
            }
            require(robot.lastSpeed == controller.robotSpeedMmS(), "nine-point controller did not pass configured speed");
            QStringList records;
            QDirIterator files(batchOutput, {"capture_*_fused_undistorted.json"}, QDir::Files, QDirIterator::Subdirectories);
            while (files.hasNext()) records << files.next();
            records.sort();
            QDirIterator originals(batchOutput, {"*_fused.jpg", "*_fused.json"}, QDir::Files, QDirIterator::Subdirectories);
            require(records.size() == 9 && !originals.hasNext(),
                    "nine-point run did not save exactly nine corrected pose JSON files without originals");
            const auto expected = collection::ninePointTargets({100,200,300,180,0,0}, 0.1, 0.1, yaw);
            for (int point = 0; point < 9; ++point) {
                QFile file(records[point]);
                require(file.open(QIODevice::ReadOnly), "saved batch pose cannot be read");
                const auto object = QJsonDocument::fromJson(file.readAll()).object();
                collection::FlangePose actual{};
                int axis = 0;
                for (const char* key : {"x", "y", "z", "rx", "ry", "rz"}) {
                    require(object.value(key).isDouble(), "saved batch pose has missing coordinates");
                    actual[axis++] = object.value(key).toDouble();
                }
                require(collection::flangeAtTarget(actual, expected[point], 0.0025), "saved pose does not match ordered grid position/Euler rotation");
            }
        }
        waitFor([&] { return robot.destroys == 1; });
        require(robot.destroys == 1 && robot.unexpected == 0, "normal cleanup failed or real SDK path was reached");
        robot.reset(); robot.stopWorks = true; robot.stopCode = sucess; robot.failLine = false;
        {
            const QString blockedOutput = temp.path() + "/blocked-output";
            QFile blocked(blockedOutput);
            require(blocked.open(QIODevice::WriteOnly), "could not prepare blocked output directory");
            blocked.close();
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, blockedOutput);
            controller.captureNinePoints(10, 10, controller.ninePointDefaultYawOffsets());
            waitFor([&] { return !controller.collectionBusy(); });
            require(!controller.motionFault() && controller.savedImageCount() == 0 && robot.lines == 1 &&
                    controller.statusMessage().contains("已保存 0/9"), "failed image save advanced or returned the robot");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.stopWorks = true; robot.stopCode = sucess; robot.failLine = false;
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            CollectionControllerTestAccess::setAppPath(controller, temp.path() + "/missing-config-dir/");
            controller.captureNinePoints(10, 10, controller.ninePointDefaultYawOffsets());
            waitFor([&] { return !controller.collectionBusy(); });
            require(!controller.motionFault() && controller.savedImageCount() == 0 && robot.lines == 0 &&
                    controller.statusMessage().contains("九点参数写入配置失败"),
                    "config write failure still moved the robot");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.stopWorks = true; robot.stopCode = sucess; robot.failLine = false;
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            auto camera = std::static_pointer_cast<Camera>(CollectionControllerTestAccess::camera(controller));
            camera->previewFrame = cv::Mat(8, 8, CV_8UC3, cv::Scalar(4, 5, 6));
            camera->blockCapture = true;
            controller.startPreview();
            controller.captureNinePoints(10, 10, controller.ninePointDefaultYawOffsets());
            waitFor([&] { return camera->previewReads >= 2 && !camera->captureEntered; }, 8000);
            require(controller.collectionBusy() && CollectionControllerTestAccess::previewTimerActive(controller),
                    "preview stopped while the nine-point robot was still moving");
            waitFor([&] { return camera->captureEntered.load(); }, 20000);
            const int frozen = camera->previewReads;
            QCoreApplication::processEvents();
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            QCoreApplication::processEvents();
            require(camera->previewReads == frozen && !CollectionControllerTestAccess::previewTimerActive(controller) &&
                    !camera->captureOverlapped && camera->activePreviewReads == 0,
                    "preview grabbed a frame during the exposure sequence");
            controller.cancelCollectionOperation();
            camera->releaseCapture = true;
            waitFor([&] { return !controller.collectionBusy(); }, 20000);
            require(controller.savedImageCount() == 0 && !controller.statusMessage().contains("九点采图完成") &&
                    CollectionControllerTestAccess::previewTimerActive(controller),
                    "cancelled exposure reported completion or left preview stopped");
            controller.stopPreview();
            require(!CollectionControllerTestAccess::previewTimerActive(controller), "user pause was overridden after nine-point capture");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.stopWorks = true; robot.stopCode = sucess; robot.failLine = false; robot.acceptLines = 9;
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            controller.captureNinePoints(10, 10, controller.ninePointDefaultYawOffsets());
            waitFor([&] { return !controller.collectionBusy(); }, 40000);
            require(!controller.motionFault() && controller.savedImageCount() == 9 && robot.lines == 10 &&
                    robot.pose != std::array<double, 6>{100,200,300,180,0,0} &&
                    controller.statusMessage().contains("已保存 9/9") &&
                    !controller.statusMessage().contains("九点采图完成"),
                    "failed final return reported the nine-point task complete");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset();
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            CollectionControllerTestAccess::tools(controller);
            require(!controller.parseTcpTarget("1,2,3,4,5,nan")["valid"].toBool(), "backend accepted non-finite target");
            require(controller.parseTcpTarget("1， 2,3,4,5,6")["values"].toList().size() == 6, "backend rejected valid target");
            controller.moveTcpToDisplay("1,2,3", "axis");
            require(!controller.collectionBusy() && robot.lines == 0, "invalid target started operation");
            robot.readDelayMs = 350;
            controller.setSelectedTcp("ToolA");
            waitFor([&] { return robot.activeReads > 0; });
            controller.setSelectedTcp("ToolB");
            require(!controller.tcpPoseValid() && controller.tcpPoseValues().isEmpty(), "tool switch retained old coordinates");
            waitFor([&] { return robot.activeReads == 0; });
            QCoreApplication::processEvents();
            require(!controller.tcpPoseValid(), "late old-tool read was published");
            robot.readDelayMs = 0;
            waitFor([&] { return controller.tcpPoseValid(); });
            require(controller.tcpPoseTool() == "ToolB" && controller.tcpPoseValues()[0].toDouble() == 120 &&
                    !controller.tcpPoseTimestamp().isEmpty(), "pose/tool/timestamp were not published together");
            robot.invalidPose = true;
            waitFor([&] { return !controller.tcpPoseValid(); });
            require(controller.tcpPoseValues().isEmpty() && controller.tcpPoseTimestamp().isEmpty(), "invalid read retained coordinates");
            robot.invalidPose = false;
            waitFor([&] { return controller.tcpPoseValid(); });
            robot.readDelayMs = 1500;
            waitFor([&] { return robot.activeReads > 0; });
            waitFor([&] { return !controller.tcpPoseValid(); });
            require(controller.tcpPoseValues().isEmpty(), "stale pose retained coordinates");
            QElapsedTimer elapsed; elapsed.start();
            controller.disconnectRobot();
            require(elapsed.elapsed() < 150 && robot.destroys == 0 && !controller.tcpPoseValid(), "disconnect blocked on telemetry or destroyed handle in use");
            waitFor([&] { return robot.destroys == 1; });
            require(robot.destroyDuringRead == 0 && !controller.tcpPoseValid(), "disconnect raced read or published late result");
        }
        robot.reset();
        {
            auto controller = std::make_unique<CollectionController>();
            CollectionControllerTestAccess::prepare(*controller, temp.path());
            CollectionControllerTestAccess::tools(*controller);
            robot.readDelayMs = 700;
            controller->setSelectedTcp("ToolA");
            waitFor([&] { return robot.activeReads > 0; });
            QElapsedTimer elapsed; elapsed.start();
            controller.reset();
            require(elapsed.elapsed() < 150 && robot.destroys == 0, "destructor joined idle telemetry or destroyed in-use handle");
            waitFor([&] { return robot.destroys == 1; });
            require(robot.destroyDuringRead == 0, "destructor raced SDK reader");
        }
        robot.reset();
        {
            auto controller = std::make_unique<CollectionController>();
            CollectionControllerTestAccess::prepare(*controller, temp.path());
            CollectionControllerTestAccess::tools(*controller);
            robot.readDelayMs = 700;
            controller->setSelectedTcp("ToolA");
            waitFor([&] { return robot.activeReads > 0; });
            controller->moveTcpToDisplay("120,200,300,180,0,0", "axis");
            QElapsedTimer elapsed; elapsed.start();
            controller.reset();
            require(elapsed.elapsed() < 150 && robot.lines == 0 && robot.destroys == 0,
                    "queued operation made destructor join telemetry or dispatch after shutdown");
            waitFor([&] { return robot.destroys == 1; });
            require(robot.destroyDuringRead == 0, "queued operation cleanup raced SDK reader");
        }
        robot.reset();
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            CollectionControllerTestAccess::tools(controller);
            controller.setSelectedTcp("ToolA");
            controller.closeCamera(); // Manual robot motion does not require camera readiness.
            controller.moveTcpToDisplay("120,200,300,180,0,0", "axis");
            require(controller.collectionBusy() && controller.manualMoveActive(), "manual move did not lock immediately");
            controller.setSelectedTcp("ToolB");
            require(controller.selectedTcp() == "ToolA", "selected tool changed during dispatch");
            waitFor([&] { return controller.motionFault(); });
            require(controller.collectionBusy() && controller.manualMoveProgress().contains("操作已锁定") && robot.lines == 1,
                    "manual failure did not preserve motion lock");
            controller.disconnectRobot();
            require(robot.destroys == 0, "manual failure allowed disconnect");
            robot.stopWorks = true;
            controller.cancelCollectionOperation();
            waitFor([&] { return !controller.collectionBusy(); });
            require(!controller.motionFault(), "manual stop retry failed to unlock after independent confirmation");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.failLine = false; robot.stopWorks = true; robot.stopCode = sucess;
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            CollectionControllerTestAccess::tools(controller);
            controller.setSelectedTcp("ToolA");
            controller.moveTcpToDisplay("120,200,300,180,0,0", "axis");
            waitFor([&] { return robot.lines > 0; });
            require(robot.lastSpeed == controller.manualLinearSpeedMmS(), "manual controller did not pass its independent configured speed");
            controller.cancelCollectionOperation();
            waitFor([&] { return !controller.collectionBusy(); });
            require(!controller.motionFault() && robot.stops > 0, "manual cancellation did not stop and verify stationary");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.failLine = false; robot.stopWorks = true; robot.stopCode = sucess;
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            CollectionControllerTestAccess::tools(controller);
            controller.setSelectedTcp("ToolA");
            controller.setManualSpeeds(100, 20);
            // ToolA's offset makes the initial TCP X=110. Preserve the full
            // destination, including a tiny orientation edit, in one command.
            controller.moveTcpToDisplay("140,200,300,180.0003,0,0", "axis");
            require(controller.collectionBusy(), "complete target did not acquire operation lock");
            waitFor([&] { return !controller.collectionBusy(); });
            require(robot.lines == 1 && robot.lastSpeed == 100 && !controller.motionFault() &&
                    robot.pose[0] == 130 && robot.pose[1] == 200 && robot.pose[2] == 300 &&
                    robot.pose[3] == 180.0003 && robot.pose[4] == 0 && robot.pose[5] == 0,
                    "X+30 controller target was segmented, slowed, rewritten or failed to arrive");
            require(controller.statusMessage().contains("TCP 操作完成"), "complete target did not report arrival");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.failLine = false; robot.stopWorks = true; robot.stopCode = sucess;
        CollectionControllerTestAccess::verifyTeaching(temp.path());
        waitFor([&] { return robot.destroys == 1; });
        robot.reset();
        {
            CollectionController controller;
            CollectionControllerTestAccess::prepare(controller, temp.path());
            CollectionControllerTestAccess::tools(controller);
            controller.setSelectedTcp("ToolA");
            waitFor([&] { return controller.tcpPoseValid(); });
            robot.destroyCode = sdkError;
            controller.disconnectRobot();
            require(controller.collectionBusy() && controller.robotConnected() && !controller.tcpPoseValid(),
                    "disconnect released session before SDK destruction completed");
            waitFor([&] { return !controller.collectionBusy(); });
            require(controller.robotConnected() && robot.destroys == 1 && controller.statusMessage().contains("断开失败"),
                    "failed destruction discarded handle or diagnostic");
            robot.destroyCode = sucess;
            controller.disconnectRobot();
            waitFor([&] { return !controller.robotConnected(); });
            require(robot.destroys == 2 && !controller.collectionBusy(), "failed destruction could not retry safely");
        }
        robot.reset(); robot.createWorks = true; robot.mode = JointPowerOff;
        {
            CollectionController controller;
            controller.connectRobot();
            require(controller.collectionBusy(), "connect did not lock while preparing");
            waitFor([&] { return controller.robotConnected() && !controller.collectionBusy(); });
            require(robot.resets == 1 && robot.powers == 1 && robot.enables == 1 && robot.mode == ProgramStop,
                    "connect no longer preserves power-off to idle to enabled sequence");
        }
        waitFor([&] { return robot.destroys == 1; });
        robot.reset(); robot.createWorks = true; robot.mode = JointPowerOff; robot.powerFails = true;
        {
            CollectionController controller;
            controller.connectRobot();
            waitFor([&] { return controller.robotConnected() && !controller.collectionBusy(); });
            require(robot.resets == 1 && robot.powers == 1 && robot.enables == 0 &&
                    controller.statusMessage().contains("上电失败") && controller.statusMessage().contains("已连接"),
                    "prepare failure enabled robot anyway or lost diagnostic/connection state");
            require(!controller.tcpPoseValid() && controller.tcpPoseStatus().contains("示教器"),
                    "failed prepare fabricated ready telemetry");
        }
        waitFor([&] { return robot.destroys == 1; });
        std::cout << "Controller settings, motion locks/recovery, stale telemetry, generation rejection, nonblocking teardown and 0.1 mm batch passed\n";
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
