#include <QGuiApplication>
#include <QClipboard>
#include <QDir>
#include <QFont>
#include <QQmlApplicationEngine>
#include <QQmlComponent>
#include <QQmlContext>
#include <QQuickImageProvider>
#include <QQuickItem>
#include <QQuickItemGrabResult>
#include <QQuickWindow>
#include <QPointer>
#include <QtTest/QTest>
#include <QtTest/QSignalSpy>
#include <qqml.h>
#include <iostream>
#include <functional>
#include <memory>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

// Match the real controller's shared NOTIFY signal: unrelated/busy changes
// notify savedImageCount even when its getter returns the same value.
class SharedCollectionState : public QObject {
    Q_OBJECT
    Q_PROPERTY(int savedImageCount READ savedImageCount WRITE setSavedImageCount NOTIFY collectionChanged)
    Q_PROPERTY(bool collectionBusy READ collectionBusy WRITE setCollectionBusy NOTIFY collectionChanged)
public:
    using QObject::QObject;
    int savedImageCount() const { return m_count; }
    bool collectionBusy() const { return m_busy; }
    void setSavedImageCount(int value) { if (value != m_count) { m_count = value; emit collectionChanged(); } }
    void setCollectionBusy(bool value) { if (value != m_busy) { m_busy = value; emit collectionChanged(); } }
    Q_INVOKABLE void copyText(const QString& value) { QGuiApplication::clipboard()->setText(value); }
    Q_INVOKABLE void beginCapture() { m_busy = true; emit collectionChanged(); }
    Q_INVOKABLE void finishCapture(bool saved) {
        m_busy = false;
        if (saved) ++m_count;
        emit collectionChanged();
    }
signals:
    void collectionChanged();
private:
    int m_count = 0;
    bool m_busy = false;
};

namespace {
std::mutex layoutWarningMutex;
QStringList layoutWarnings;
QtMessageHandler previousMessageHandler = nullptr;
void captureLayoutWarnings(QtMsgType type, const QMessageLogContext& context, const QString& message) {
    if (message.contains("Binding loop", Qt::CaseInsensitive) ||
        (message.contains("polish", Qt::CaseInsensitive) && message.contains("loop", Qt::CaseInsensitive)) ||
        message.contains("recursive rearrange", Qt::CaseInsensitive)) {
        std::lock_guard<std::mutex> lock(layoutWarningMutex);
        layoutWarnings.append(message);
    }
    if (previousMessageHandler) previousMessageHandler(type, context, message);
    else std::cerr << message.toStdString() << '\n';
}
class LayoutWarningCapture {
public:
    LayoutWarningCapture() { previousMessageHandler = qInstallMessageHandler(captureLayoutWarnings); }
    ~LayoutWarningCapture() { qInstallMessageHandler(previousMessageHandler); }
    QStringList warnings() const {
        std::lock_guard<std::mutex> lock(layoutWarningMutex);
        return layoutWarnings;
    }
};
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
class Preview : public QQuickImageProvider {
public:
    Preview() : QQuickImageProvider(QQuickImageProvider::Image) {}
    QImage requestImage(const QString&, QSize* size, const QSize&) override {
        QImage image(640, 480, QImage::Format_RGB32);
        image.fill(QColor("#141c27"));
        if (size) *size = image.size();
        return image;
    }
};
}

int main(int argc, char** argv) {
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))
        qputenv("QT_QPA_PLATFORM", "offscreen");
    qputenv("QT_QUICK_BACKEND", "software");
    QGuiApplication app(argc, argv);
    qmlRegisterType<SharedCollectionState>("CollectTest", 1, 0, "SharedCollectionState");
    try {
        LayoutWarningCapture layoutWarningCapture;
        std::unique_ptr<QObject> controller;
        QQmlApplicationEngine engine;
        QQmlComponent mock(&engine);
        mock.setData(R"QML(
import QtQuick 2.15
import CollectTest 1.0
SharedCollectionState {
    id: mockController
    property var metering: ({})
    property int meteringLightCamera: 0
    property int meteringCalls: 0
    property int scanRange: -1
    function startMetering(light,down,up,approved,r1,r2) { meteringCalls++; scanRange = down+up }
    property bool cameraOpened: false
    property bool camera2Opened: false
    property bool dualCameraMode: false
    property bool dualCameraReady: false
    property int activePreviewCamera: 1
    property bool camera1Healthy: false
    property bool camera2Healthy: false
    property string camera2StatusMessage: "相机 2 未连接"
    property bool previewActive: false
    property bool previewVisible: true
    property size previewDisplaySize: Qt.size(1280, 960)
    property bool robotConnected: false
    property bool undistortionReady: false
    property bool undistortionEnabled: false
    property string undistortionStatus: "未找到手眼文件，去畸变不可用"
    property string undistortionProjection: "opencv_alpha1_v1"
    property string imageSaveFormat: "jpg"
    property bool undistortion2Ready: true
    property bool undistortion2Enabled: false
    property string undistortion2Status: "相机 2 去畸变参数已加载，标定分辨率 4024×3036"
    property string cameraBackend: "mvs"
    property string cameraIp: "192.168.66.253"
    property int previewWidth: 4024
    property int previewHeight: 3036
    property string cameraModel: "MVS"
    property int cameraActualWidth: 4024
    property int cameraActualHeight: 3036
    property int cameraExposureUs: 12000
    property int cameraActualExposureUs: 12000
    property string camera2Ip: ""
    property string camera2Sn: ""
    property int preview2Width: 4024
    property int preview2Height: 3036
    property string camera2Model: "MVS-2"
    property int camera2ActualWidth: 4024
    property int camera2ActualHeight: 3036
    property int camera2ExposureUs: 12000
    property int camera2ActualExposureUs: 12000
    property int camera2Gain: 3
    property string handEyePath: "/tmp/calibration.yaml"
    property string handEyePath2: "/tmp/cam2_calibration.yaml"
    property string outputDirectory: "/tmp/collect-ui-check"
    property string exposureList: "5000,8500,14500,25000"
    property string exposure2List: "5000,8500,14500,25000"
    property string lastCapturePath: ""
    property string lastCapturePath2: ""
    property int savedGroupCount: 0
    property string lastCaptureTime: ""
    property int savedPoseCount: 0
    property string pointName: ""
    property bool poseFailure: false
    property var tcpNames: []
    property string selectedTcp: ""
    signal tcpToolsChanged()
    onSelectedTcpChanged: tcpToolsChanged()
    property string ninePointProgress: ""
    readonly property var ninePointDefaultYawOffsets: [0,15,-15,-20,0,20,15,-15,0]
    property real ninePointOffsetXMm: 10
    property real ninePointOffsetYMm: 10
    property var ninePointYawOffsets: [0,15,-15,-20,0,20,15,-15,0]
    property bool motionFault: false
    property int ninePointCalls: 0
    property int configuredPointCalls: 0
    property bool configuredSaveOriginal: false
    property real lastNinePointX: 0
    property real lastNinePointY: 0
    property var lastNinePointAngles: []
    property string currentTcp: "探针A"
    property bool tcpListFailure: false
    property string robotIp: "192.168.66.14"
    property int robotSpeedMmS: 10
    property string statusMessage: "界面检查"
    signal frameUpdated()
    signal frameCleared()
    function openCamera() {
        cameraOpened = true
        camera1Healthy = true
        if (dualCameraMode) {
            camera2Opened = true
            camera2Healthy = true
            camera2StatusMessage = "相机 2 就绪"
        }
    }
    function closeCamera() {
        previewActive = false
        cameraOpened = false
        camera2Opened = false
        dualCameraReady = false
        camera1Healthy = false
        camera2Healthy = false
        undistortionEnabled = false
        undistortion2Enabled = false
        frameCleared()
    }
    function startPreview() {
        previewActive = true
        if (dualCameraMode && cameraOpened && camera2Opened) dualCameraReady = true
        frameUpdated()
    }
    function stopPreview() { previewActive = false; dualCameraReady = false }
    function togglePreviewCamera() {
        if (!dualCameraMode) return
        activePreviewCamera = activePreviewCamera === 1 ? 2 : 1
        frameCleared()
        frameUpdated()
    }
    onActivePreviewCameraChanged: { frameCleared(); if (previewActive) frameUpdated() }
    function toggleUndistortion2() { undistortion2Enabled = !undistortion2Enabled }
    property bool captureFailure: false
    property bool captureCancelled: false
    function mockPhoto() { capturePhoto(false) }
    property bool dualShotRaw: false
    function capturePhoto(saveOriginal) {
        dualShotRaw = !!saveOriginal
        beginCapture() // beginCollectionOperation notifies before increment
        var saved = !captureFailure && !captureCancelled
        if (saved) lastCaptureTime = Qt.formatTime(new Date(), "hh:mm:ss")
        finishCapture(saved) // one shared completion NOTIFY
    }
    function openCollectionFolder() {}
    function refreshTcpTools() {
        if (collectionBusy || !robotConnected) return
        var previous = selectedTcp
        tcpNames = tcpListFailure ? [] : ["探针A", "探针B", "夹具中心"]
        selectedTcp = tcpNames.indexOf(previous) >= 0 ? previous :
            previous === "" && tcpNames.indexOf(currentTcp) >= 0 ? currentTcp : ""
        statusMessage = tcpListFailure ? "TCP 列表读取失败" : "已加载 TCP 列表"
    }
    function saveTcpPose(name) {
        if (collectionBusy || !robotConnected || !selectedTcp) return
        pointName = name
        if (poseFailure) { statusMessage = "TCP 位姿读取失败，未保存点位文件"; return }
        savedPoseCount++
        statusMessage = "TCP 坐标已保存：tcp_" + selectedTcp + "_" + (name || "20261015_123456_001") + ".json"
    }
    function connectRobot() { robotConnected = true; refreshTcpTools(); tcpPoseTool = selectedTcp; tcpPoseValid = true; tcpPoseStatus = "位姿已更新" }
    function disconnectRobot() { robotConnected = false; tcpNames = []; selectedTcp = ""; tcpPoseValid = false; tcpPoseStatus = "机器人未连接" }
    property var tcpPoseValues: [100.125, -20.0, 300, 0, 179.5, 0]
    property bool cameraTcpSelected: false
    property bool tcpPoseValid: false
    property string tcpPoseStatus: "机器人未连接"
    property string tcpPoseTimestamp: "12:34:56.100"
    property string tcpPoseTool: ""
    property bool tcpPoseFresh: true
    property string orientationMode: "axis"
    readonly property var tcpDisplayPoseValues: tcpPoseValues.map(function(v,i) { return i >= 3 && orientationMode === "euler" ? v + 1 : v })
    property real manualLinearSpeedMmS: 10
    property real manualAngularSpeedDegS: 5
    property bool jogActive: false
    property int jogCalls: 0
    property int jogStops: 0
    property int jogHeartbeats: 0
    property int activeLease: 0
    property string previewPositiveX: "none"
    property string previewPositiveY: "none"
    function setManualSpeeds(linear, angular) { manualLinearSpeedMmS = linear; manualAngularSpeedDegS = angular }
    function beginTcpJog(axis, sign, mode) { jogCalls++; activeLease = jogCalls; jogActive = true; return activeLease }
    function renewTcpJog(token) { if (token === activeLease && jogActive) jogHeartbeats++ }
    function stopTcpJog(token) { if (token === activeLease && jogActive) { jogStops++; jogActive = false } }
    property bool conversionFailure: false
    function convertTcpPose(text, from, to) {
        if (conversionFailure) return {valid: false, error: "模拟欧拉奇异点：转换失败", values: []}
        var result = parseTcpTarget(text)
        if (result.valid && from !== to) result.values = result.values.map(function(v,i) { return i < 3 ? v : v + (to === "euler" ? 1 : -1) })
        return result
    }
    function copyCurrentTcpCoordinates(mode) { copyText(tcpDisplayPoseValues.map(function(v) { return Number(v).toFixed(2) }).join(",")) }
    function setPreviewDirections(x,y) {
        previewPositiveX = x
        var allowed = x === "none" ? ["none"] : x === "left" || x === "right" ? ["up", "down"] : ["left", "right"]
        previewPositiveY = allowed.indexOf(y) >= 0 ? y : allowed[0]
    }
    property bool manualMoveActive: false
    property string manualMoveProgress: ""
    property int manualMoveCalls: 0
    property string lastTarget: ""
    property string settingsFailure: ""
    property int settingsCalls: 0
    property bool diagnosticsOpened: false
    function parseTcpTarget(text) {
        var parts = text.replace(/，/g, ",").split(",")
        if (parts.length !== 6) return {valid: false, error: "请输入六个逗号分隔的数值", values: []}
        var values = []
        for (var i = 0; i < 6; ++i) {
            if (parts[i].trim() === "" || !isFinite(Number(parts[i])))
                return {valid: false, error: "目标坐标必须是有限数值", values: []}
            values.push(Number(parts[i]))
        }
        return {valid: true, error: "", values: values}
    }
    function moveTcpToDisplay(text, mode) { manualMoveCalls++; lastTarget = text; manualMoveActive = true; collectionBusy = true; manualMoveProgress = "正在移动" }
    property bool jointTelemetryFresh: true
    readonly property bool jointAnglesReady: robotConnected && jointTelemetryFresh
    property var jointAngleValues: [1.125, -2, 3, 4, 5, 6]
    property string savedJointPointName: ""
    property int jointMoveCalls: 0
    property string lastJointTarget: ""
    function moveImportedPose(kind) { moveTcpToDisplay(kind, "axis") }
    function saveJointAngles(name) {
        savedJointPointName = name
        statusMessage = "关节角已保存：" + name + ".json"
    }
    function moveToJointAngles(text) {
        jointMoveCalls++
        lastJointTarget = text
        manualMoveActive = true
        collectionBusy = true
    }
    property bool settingsSaving: false
    property bool coordinatesImporting: false
    property int coordinateDialogCalls: 0
    signal coordinatesImported(string coordinates, string kind, string tcpName, string error)
    function chooseCoordinateFile() { coordinateDialogCalls++ }
    property int settingsDelay: 0
    property var pendingSettings
    property bool submittedCamera2Settings: false
    signal settingsFinished(string error)
    property Timer settingsTimer: Timer { interval: mockController.settingsDelay; onTriggered: mockController.finishSettings() }
    function applySettings(values) {
        settingsCalls++
        settingsSaving = true; collectionBusy = true
        pendingSettings = JSON.parse(JSON.stringify(values))
        submittedCamera2Settings = ["camera2Ip", "camera2Sn", "preview2Width", "preview2Height",
            "camera2ExposureUs", "camera2Gain", "exposure2List"].some(function(key) { return key in values })
        settingsTimer.start()
    }
    function finishSettings() {
        var values = pendingSettings
        var error = settingsFailure
        if (!error && (!/^\d+$/.test(String(values.robotSpeedMmS)) || Number(values.robotSpeedMmS) < 1 || Number(values.robotSpeedMmS) > 1000))
            error = "移动速度须为 1～1000 mm/s 范围内的整数"
        if (!error) {
            cameraIp = values.cameraIp
            robotIp = values.robotIp; robotSpeedMmS = Number(values.robotSpeedMmS)
            previewWidth = Number(values.previewWidth); previewHeight = Number(values.previewHeight)
            cameraExposureUs = Number(values.cameraExposureUs)
            undistortionProjection = values.undistortionProjection
            imageSaveFormat = values.imageSaveFormat
            exposureList = values.exposureList
            if (dualCameraMode) {
                camera2Ip = values.camera2Ip; camera2Sn = values.camera2Sn
                preview2Width = Number(values.preview2Width); preview2Height = Number(values.preview2Height)
                camera2ExposureUs = Number(values.camera2ExposureUs); camera2Gain = Number(values.camera2Gain)
                exposure2List = values.exposure2List
            }
        }
        settingsSaving = false; collectionBusy = false
        settingsFinished(error)
    }
    function openDiagnosticFolder() { diagnosticsOpened = true }
    function captureNinePoints(x, y, angles, saveOriginal) {
        dualShotRaw = !!saveOriginal
        lastNinePointAngles = angles.slice()
        ninePointCalls++; lastNinePointX = x; lastNinePointY = y
        collectionBusy = true
        ninePointProgress = "第 1/9 点 · X− / Y+ · 正在采集及保存"
    }
    property int axesMode: 0
    property string submittedRevision: ""
    signal configuredPreviewChanged(var summary)
    function configuredPointSummary() {
        let items = []
        let axes = axesMode === 0 ? [5] : axesMode === 1 ? [0, 4, 5] : [0, 1, 2, 3, 4, 5]
        for (let i = 1; i <= 20; ++i) {
            const a = [i % 2 ? 10 : -10, 2, 3, -4, -5, (i % 3 - 1) * 15]
            items.push({number: i + 1, offsets: a.map(function(v, j) { return axes.indexOf(j) >= 0 ? v : 0 })})
        }
        return {count: 20, error: "", points: items, axes: axes, revision: "plan" + axesMode}
    }
    function captureConfiguredPoints(saveOriginal, revision) {
        submittedRevision = revision
        if (revision !== "plan" + axesMode) {
            configuredPreviewChanged(configuredPointSummary())
            return
        }
        configuredPointCalls++
        configuredSaveOriginal = saveOriginal
        collectionBusy = true
    }
    function cancelCollectionOperation() { if (!motionFault) { collectionBusy = false; manualMoveActive = false; jogActive = false } }
    function toggleUndistortion() { undistortionEnabled = !undistortionEnabled }
}
)QML", QUrl());
        controller.reset(mock.create());
        require(controller != nullptr, "mock controller failed");
        engine.rootContext()->setContextProperty("collectionController", controller.get());
        engine.rootContext()->setContextProperty("appVersion", "UI test");
        engine.rootContext()->setContextProperty("appGitCommit", "123abcd");
        engine.addImageProvider("camera", new Preview);
        engine.load(QUrl("qrc:///qml/Collection.qml"));
        require(!engine.rootObjects().isEmpty(), "collection QML did not load");
        auto* window = qobject_cast<QQuickWindow*>(engine.rootObjects().front());
        require(window != nullptr, "missing collection window");
        window->requestActivate();
        require(QTest::qWaitForWindowActive(window), "collection window did not become active");
        // Offscreen Qt can scale down the initial window. Start the wide controls test in logical pixels.
        window->resize(1280, 850);
        QTest::qWait(100);
        std::function<QQuickItem*(QQuickItem*, const QString&)> findVisual =
            [&](QQuickItem* parent, const QString& name) -> QQuickItem* {
                if (parent->objectName() == name) return parent;
                for (auto* child : parent->childItems())
                    if (auto* found = findVisual(child, name)) return found;
                return nullptr;
            };
        auto item = [&](const char* name) {
            auto* result = findVisual(window->contentItem(), QString::fromLatin1(name));
            if (!result) throw std::runtime_error(std::string("missing UI action: ") + name);
            return result;
        };
        auto click = [&](QQuickItem* action) {
            if (!action->isVisible() || !action->isEnabled())
                throw std::runtime_error("unavailable UI control: " + action->objectName().toStdString());
            QTest::mouseClick(window, Qt::LeftButton, Qt::NoModifier,
                              action->mapToScene(QPointF(action->width()/2, action->height()/2)).toPoint());
            QTest::qWait(20);
        };
        auto bounds = [](QQuickItem* action) {
            return QRectF(action->mapToScene(QPointF()), QSizeF(action->width(), action->height()));
        };
        auto invoke = [&](const char* method) { require(QMetaObject::invokeMethod(controller.get(), method), "mock invocation failed"); QTest::qWait(10); };
        auto text = [&](const char* name) { return item(name)->property("text").toString(); };
        auto setText = [&](const char* name, const QString& value) {
            item(name)->setProperty("text", value); QTest::qWait(20);
        };
        auto snapshot = [](QQuickItem* target) {
            const auto result = target->grabToImage();
            require(bool(result), "screenshot could not start");
            QSignalSpy completed(result.data(), &QQuickItemGrabResult::ready);
            if (result->image().isNull()) completed.wait(2000);
            require(!result->image().isNull(), "screenshot was empty");
            return result->image();
        };
        auto screenshot = [&](const char* path) {
            return snapshot(window->contentItem()).save(QString::fromLocal8Bit(path));
        };
        auto layoutShot = [&](const QString& name) {
            if (argc <= 11) return;
            const QDir out(QString::fromLocal8Bit(argv[11]));
            require(screenshot(out.filePath(name + ".png").toLocal8Bit().constData()), "layout screenshot failed");
        };
        auto pageIs = [&](const char* value) { return window->property("page").toString() == value; };
        auto count = [&]() { return controller->property("savedImageCount").toInt(); };
        auto* imageArea = item("captureImageArea");
        auto* animation = window->findChild<QObject*>("shutterFlashAnimation");
        require(animation, "missing shutter feedback");
        QSignalSpy flashes(animation, SIGNAL(started()));
        require(flashes.isValid(), "cannot observe shutter feedback");
        invoke("collectionChanged");
        require(flashes.count() == 0, "unchanged count flashed");
        invoke("mockPhoto");
        require(flashes.count() == 1, "successful capture did not flash once");
        const auto lastCaptureTime = controller->property("lastCaptureTime").toString();
        require(!lastCaptureTime.isEmpty() && text("savedCountSummary").endsWith(lastCaptureTime), "saved summary did not show backend capture time");
        invoke("collectionChanged");
        require(flashes.count() == 1, "shared NOTIFY flashed unchanged count");
        controller->setProperty("captureFailure", true); invoke("mockPhoto");
        require(flashes.count() == 1 && controller->property("lastCaptureTime").toString() == lastCaptureTime, "failed capture changed saved history");
        controller->setProperty("captureFailure", false);
        controller->setProperty("savedImageCount", 0);
        require(imageArea->property("seenCount").toInt() == 0 && !animation->property("running").toBool(), "reset retained shutter history");
        std::unique_ptr<QObject> replacement(mock.create());
        replacement->setProperty("savedImageCount", 9);
        window->setProperty("controller", QVariant::fromValue(replacement.get()));
        require(imageArea->property("seenCount").toInt() == 9 && flashes.count() == 1, "replacement flashed historical count");
        invoke("mockPhoto");
        require(flashes.count() == 1, "old controller flashed after replacement");
        window->setProperty("controller", QVariant::fromValue(controller.get()));
        controller->setProperty("savedImageCount", 0);

        require(!item("captureButton")->isEnabled(), "capture available without preview");
        require(!findVisual(window->contentItem(), "levelButton"), "removed levelling action remains");
        click(item("openCameraButton"));
        click(item("connectRobotButton"));
        require(item("captureButton")->isEnabled(), "camera connect did not start preview");
        require(controller->property("previewVisible").toBool(), "main page did not enable preview processing");
        click(item("meteringButton"));
        require(!item("meteringScan")->property("checked").toBool(), "motion enabled by default");
        click(item("meteringScan"));
        require(!item("meteringStart")->isEnabled(), "height search does not require field check");
        layoutShot("metering-preflight");
        click(item("meteringApproved"));
        click(item("meteringStart"));
        require(controller->property("scanRange").toInt()==60,"expected +/-30 mm");
        click(item("meteringButton"));
        click(item("meteringStart"));
        require(controller->property("scanRange").toInt()==0,"motion approval leaked between sessions");
        QVariantMap eye{{"before",""},{"after",""},{"us",12000},{"gain",3.02},{"score",.90}};
        controller->setProperty("metering",QVariantMap{{"review",true},{"eyes",QVariantList{eye,eye}},
            {"height",205.8},{"offset",15},{"pulse",490},{"source",1}});
        QTest::qWait(30);
        layoutShot("metering-review");
        controller->setProperty("metering",QVariantMap{});
        QTest::qWait(30);
        const auto normalStatusColor = item("globalStatus")->property("color").value<QColor>();
        const auto previousStatus = controller->property("statusMessage");
        controller->setProperty("motionFault", true);
        const auto errorStatusColor = item("globalStatus")->property("color").value<QColor>();
        controller->setProperty("motionFault", false);
        require(errorStatusColor != normalStatusColor, "motion fault has no distinct status color");
        for (const auto& message : {QStringLiteral("TCP 位置或姿态发生意外变化，请停止后重新开始示教"),
                                   QStringLiteral("停止指令失败（错误码 17），请在示教器确认机器人状态"),
                                   QStringLiteral("TCP 状态读取过慢，请检查机器人连接后重试"),
                                   QStringLiteral("TCP 移动超时，请检查机器人连接和状态")}) {
            controller->setProperty("statusMessage", message);
            require(item("globalStatus")->property("color").value<QColor>() == errorStatusColor,
                    "motion error was displayed as a healthy status");
        }
        controller->setProperty("statusMessage", previousStatus);
        click(item("captureButton"));
        require(count() == 1, "capture action failed");
        window->contentItem()->forceActiveFocus();
        QTest::keyClick(window, Qt::Key_Space); QTest::qWait(20);
        require(count() == 2, "main capture shortcut failed");
        require(!findVisual(window->contentItem(), "manualPageButton") && !findVisual(window->contentItem(), "operationLog"), "duplicate page or full log remains");
        auto* teach = item("tcpTeachCard");
        require(text("tcpAxis0") == "100.13" && item("copyPoseButton")->isEnabled(), "actual pose unavailable");
        click(item("copyPoseButton"));
        require(QGuiApplication::clipboard()->text() == "100.13,-20.00,300.00,0.00,179.50,0.00", "current pose copy order changed");
        controller->setProperty("tcpPoseFresh", false); QTest::qWait(10);
        require(!item("jog0Plus")->isEnabled() && !item("copyPoseButton")->isEnabled() && text("tcpAxis0") == "—", "stale telemetry permits teaching");
        controller->setProperty("tcpPoseFresh", true);
        controller->setProperty("selectedTcp", "探针B"); QTest::qWait(10);
        require(!item("copyPoseButton")->isEnabled(), "previous tool remains copyable");
        controller->setProperty("tcpPoseTool", "探针B"); QTest::qWait(10);
        auto editAxis = [&](int axis, const QString& value) {
            auto* field = item(("tcpAxis" + std::to_string(axis)).c_str());
            field->forceActiveFocus(); QTest::keyClick(window, Qt::Key_A, Qt::ControlModifier);
            for (const auto ch : value) QTest::keyClick(window, ch.toLatin1()); QTest::qWait(20);
        };
        controller->setProperty("cameraTcpSelected", true); QTest::qWait(10);
        require(item("tcpAxis0")->property("readOnly").toBool() && !item("jog0Plus")->isEnabled() &&
                !item("manualMoveButton")->isEnabled() && item("copyPoseButton")->isEnabled() &&
                item("savePoseButton")->isEnabled(), "virtual TCP must allow copy/save only");
        editAxis(0, "300");
        require(!teach->property("targetDraft").toBool(), "camera TCP accepted a draft");
        controller->setProperty("cameraTcpSelected", false); QTest::qWait(10);
        editAxis(0, "111.25");
        const auto frozenTarget = teach->property("targetText").toString();
        controller->setProperty("tcpPoseValues", QVariantList{101.0, -21.0, 301.0, 2.0, 178.5, 3.0}); QTest::qWait(20);
        require(teach->property("targetDraft").toBool() && teach->property("targetText").toString() == frozenTarget && text("tcpAxis1").toDouble() == -20.0, "telemetry mutated frozen target");
        invoke("tcpToolsChanged");
        require(teach->property("targetDraft").toBool() && teach->property("targetText").toString() == frozenTarget, "same-tool refresh erased target draft");
        require(item("actualPoseWhileEditing")->isVisible() && text("actualPoseWhileEditing").contains("101.00") && !item("jog0Plus")->isEnabled(), "draft does not isolate target and actual");
        click(item("copyPoseButton"));
        require(QGuiApplication::clipboard()->text().startsWith("101.00,-21.00,301.00"), "copy copied draft instead of actual");
        auto* modeSelector = item("orientationModeSelector");
        controller->setProperty("conversionFailure", true);
        modeSelector->forceActiveFocus();
        QTest::keyClick(window, Qt::Key_Down); QTest::qWait(20);
        require(modeSelector->property("currentIndex").toInt() == 0 &&
            controller->property("orientationMode").toString() == "axis" &&
            teach->property("targetText").toString() == frozenTarget && teach->property("feedback").toString().contains("转换失败") &&
            controller->property("manualMoveCalls").toInt() == 0 && controller->property("jogCalls").toInt() == 0,
            "failed conversion left selector, interpretation or target out of sync");
        controller->setProperty("conversionFailure", false);
        QTest::keyClick(window, Qt::Key_Down); QTest::qWait(20);
        require(modeSelector->property("currentIndex").toInt() == 1 && controller->property("orientationMode").toString() == "euler" && text("tcpAxis3").toDouble() == 1.0 && teach->property("feedback").toString().isEmpty() && controller->property("manualMoveCalls").toInt() == 0, "representation switch did not convert frozen target and clear previous error without motion");
        item("tcpAxis0")->forceActiveFocus(); QTest::keyClick(window, Qt::Key_Return); QTest::keyClick(window, Qt::Key_Space);
        require(controller->property("manualMoveCalls").toInt() == 0 && count() == 2, "target keyboard activated motion/capture");
        click(item("useCurrentPoseButton"));
        require(!teach->property("targetDraft").toBool() && text("tcpAxis0") == "101.00", "discard did not resume telemetry");
        click(item("axisModeButton"));
        require(modeSelector->property("currentIndex").toInt() == 0 && text("tcpAxis3") == "2.00",
                "wide axis selector did not update the live display");
        click(item("eulerModeButton"));
        require(modeSelector->property("currentIndex").toInt() == 1 && text("tcpAxis3") == "3.00",
                "wide Euler selector did not update the live display");
        auto press = [&](QQuickItem* target) { QTest::mousePress(window, Qt::LeftButton, Qt::NoModifier, target->mapToScene(QPointF(target->width()/2,target->height()/2)).toPoint()); };
        auto release = [&](QQuickItem* target) { QTest::mouseRelease(window, Qt::LeftButton, Qt::NoModifier, target->mapToScene(QPointF(target->width()/2,target->height()/2)).toPoint()); QTest::qWait(20); };
        auto* jog = item("jog0Plus");
        press(jog); QTest::qWait(120); release(jog);
        require(controller->property("jogCalls").toInt() == 0, "short click started jog");
        press(jog); QTest::qWait(380);
        require(controller->property("jogCalls").toInt() == 1 && controller->property("jogHeartbeats").toInt() > 0, "hold did not acquire and renew motion lease");
        release(jog);
        require(!controller->property("jogActive").toBool() && controller->property("jogStops").toInt() == 1, "release did not stop jog");
        auto startHold = [&] {
            press(jog);
            require(QTest::qWaitFor([&] { return controller->property("jogActive").toBool(); }, 1000),
                    "long press failed to start jog before cancellation");
        };
        startHold(); QTest::mouseMove(window, QPoint(1,1)); QTest::qWait(30); release(jog);
        require(!controller->property("jogActive").toBool() && controller->property("jogStops").toInt() == 2, "pointer leave did not stop jog");
        startHold(); window->hide(); QTest::qWait(30);
        require(!controller->property("jogActive").toBool(), "hidden window did not stop jog");
        window->show(); window->requestActivate(); require(QTest::qWaitForWindowActive(window), "window did not reactivate"); release(jog);
        startHold();
        QQuickWindow otherWindow; otherWindow.show(); otherWindow.requestActivate();
        require(QTest::qWaitForWindowActive(&otherWindow), "cannot test window blur"); QTest::qWait(30);
        require(!controller->property("jogActive").toBool(), "window blur did not stop jog");
        otherWindow.hide(); window->requestActivate(); require(QTest::qWaitForWindowActive(window), "main window did not reactivate after blur"); release(jog);
        startHold();
        require(QMetaObject::invokeMethod(item("jogSurface0Plus"), "canceled"), "cannot cancel pointer gesture"); QTest::qWait(20);
        require(!controller->property("jogActive").toBool(), "canceled pointer gesture did not stop jog"); release(jog);
        press(jog); QTest::qWait(100); window->setProperty("page", "settings"); QTest::qWait(220); release(jog);
        require(controller->property("jogCalls").toInt() == 5, "page change did not cancel pending hold");
        window->setProperty("page", "main"); QTest::qWait(20);
        const auto initialSize = window->size();
        startHold();
        window->resize(1024,740);
        require(QTest::qWaitFor([&] { return !controller->property("jogActive").toBool() && !teach->property("jogHeld").toBool(); }, 1000),
                "changing layout while pressed did not stop jogging");
        release(jog);
        window->resize(initialSize); QTest::qWait(100);
        auto* speedEditor = item("manualLinearSpeedInput");
        speedEditor->forceActiveFocus();
        for (const auto size : {QSize(760,600), initialSize}) {
            window->resize(size); QTest::qWait(100);
            require(speedEditor->hasActiveFocus() && !window->property("shortcutReady").toBool(),
                    "changing layout during speed editing re-enabled capture shortcuts");
        }
        require(QMetaObject::invokeMethod(controller.get(), "setPreviewDirections", Q_ARG(QVariant, QVariant("right")), Q_ARG(QVariant, QVariant("right"))), "direction update failed"); QTest::qWait(10);
        require(item("previewDirectionY")->property("choices").toList().size() == 2 && controller->property("previewPositiveY").toString() == "up", "directions not perpendicular");
        invoke("frameUpdated");
        require(item("previewDirectionGizmo")->isVisible(), "preview direction gizmo missing");
        auto checkArrows = [&](bool down) {
            const auto image = snapshot(item("previewDirectionGizmo"));
            const auto center = image.rect().center();
            const int offset = image.width() / 6;
            const auto x = image.pixelColor(center + QPoint(offset, 0));
            const auto y = image.pixelColor(center + QPoint(0, down ? offset : -offset));
            require(x.red() > 160 && x.red() > x.green() && y.green() > 150 && y.green() > y.red(),
                    "preview direction arrows missing or pointing the wrong way");
        };
        checkArrows(false);
        invoke("frameCleared");
        controller->setProperty("previewPositiveY", "down");
        invoke("frameUpdated");
        checkArrows(true);
        controller->setProperty("previewPositiveY", "up");
        controller->setProperty("cameraExposureUs", 33333);
        controller->setProperty("cameraActualExposureUs", 33333); invoke("frameUpdated");
        require(text("frameMetadata").contains("33333"), "frame metadata not updated");
        const QString legacyExposure2List = "5000,5000";
        controller->setProperty("exposure2List", legacyExposure2List);
        click(item("settingsButton"));
        require(pageIs("settings"), "settings navigation failed");
        require(!controller->property("previewVisible").toBool() && controller->property("previewActive").toBool(), "settings did not suspend processing while preserving preview intent");
        const auto hiddenFrameLabel = text("frameMetadata");
        controller->setProperty("cameraActualExposureUs", 44444);
        invoke("frameUpdated");
        require(text("frameMetadata") == hiddenFrameLabel, "hidden preview still refreshed the image");
        auto* exposureField = item("exposureInput");
        require(QMetaObject::invokeMethod(item("settingsPage"), "reload"), "settings reload failed");
        require(item("exposureInput") == exposureField, "settings reload recreated exposure controls");
        auto* settingsPage = item("settingsPage");
        require(text("robotSpeedInput") == "10", "speed input did not show current speed");
        require(!item("settingsCam2SubTab")->isVisible() && item("cameraIpInput")->isVisible() &&
                !settingsPage->property("dirty").toBool(), "single mode did not load clean camera1 settings");
        setText("robotSpeedInput", "1000");
        require(controller->property("robotSpeedMmS").toInt() == 10 && settingsPage->property("dirty").toBool(), "draft speed applied before save");
        controller->setProperty("collectionBusy", true); QTest::qWait(10);
        require(!item("robotSpeedInput")->isEnabled(), "motion did not lock speed input");
        controller->setProperty("collectionBusy", false);
        require(!item("cameraIpInput")->isEnabled() && !item("robotIpInput")->isEnabled(), "connected device IP remains editable");
        click(item("settingsTab1"));
        auto* projection = item("undistortionProjectionSelector");
        require(projection->isVisible() && projection->property("currentIndex").toInt() == 0,
                "projection setting did not load the historical default");
        require(QMetaObject::invokeMethod(projection, "activated", Q_ARG(int, 1)) &&
                settingsPage->property("undistortionProjection").toString() == "square_pixels_v1" &&
                controller->property("undistortionProjection").toString() == "opencv_alpha1_v1",
                "production projection should be a draft until saved");
        click(item("settingsTab2"));
        auto* imageFormat = item("imageSaveFormatSelector");
        require(imageFormat->isVisible() && imageFormat->property("currentText").toString() == "JPG" &&
                QMetaObject::invokeMethod(imageFormat, "activated", Q_ARG(int, 1)) &&
                settingsPage->property("imageSaveFormat").toString() == "png" &&
                controller->property("imageSaveFormat").toString() == "jpg",
                "storage should default to JPG and stage a PNG selection");
        click(item("settingsTab1"));
        require(!item("preview2ExposureInput")->isVisible() && !item("exposure2Input")->isVisible() &&
                !item("undistortion2Button")->isVisible() && settingsPage->property("exposure2Error").toString().isEmpty(),
                "single mode exposed camera2 imaging settings or validation");
        const int singleDirtyCount = settingsPage->property("dirtyCount").toInt();
        setText("exposure2Input", "invalid");
        require(settingsPage->property("dirtyCount").toInt() == singleDirtyCount,
                "hidden camera2 draft contributed to single mode dirty count");
        setText("previewExposureInput", "15000");
        require(controller->property("cameraExposureUs").toInt() == 33333 && settingsPage->property("dirty").toBool(), "draft changed backend before explicit save");
        std::vector<std::pair<const char*, QPointer<QQuickItem>>> settingsControls;
        for (const char* name : {"cameraIpInput", "robotIpInput", "robotSpeedInput", "resolutionWidthInput", "resolutionHeightInput",
                                 "previewExposureInput", "exposureInput", "exposureInput2", "exposureInput3", "exposureInput4", "exposureInput5"})
            settingsControls.emplace_back(name, item(name));
        const auto exposureDraft = text("exposureInput");
        const int settingsCallsBeforeTabs = controller->property("settingsCalls").toInt();
        for (int cycle = 0; cycle < 3; ++cycle) {
            for (int tab = 0; tab < 3; ++tab) {
                click(item(("settingsTab" + std::to_string(tab)).c_str()));
                require(settingsPage->property("tab").toInt() == tab, "settings tab did not change");
                for (const auto& control : settingsControls)
                    require(control.second && item(control.first) == control.second.data(), "settings tab recreated a draft control");
                require(text("robotSpeedInput") == "1000" && text("previewExposureInput") == "15000" && text("exposureInput") == exposureDraft &&
                        settingsPage->property("dirty").toBool(), "settings tab discarded draft values");
                require(controller->property("robotSpeedMmS").toInt() == 10 && controller->property("cameraExposureUs").toInt() == 33333 &&
                        controller->property("settingsCalls").toInt() == settingsCallsBeforeTabs, "settings tab applied draft configuration");
                require(!controller->property("previewVisible").toBool() && controller->property("previewActive").toBool(), "settings tab resumed hidden preview");
            }
        }
        click(item("settingsTab1"));
        item("previewExposureInput")->forceActiveFocus();
        const int beforeSettings = count();
        QTest::keyClick(window, Qt::Key_Return);
        QTest::keyClick(window, Qt::Key_S, Qt::ControlModifier);
        require(count() == beforeSettings && controller->property("settingsCalls").toInt() == 0, "settings keyboard triggered capture or saving");
        controller->setProperty("settingsFailure", "配置保存失败：只读目录");
        controller->setProperty("settingsDelay", 150);
        click(item("saveSettingsButton"));
        require(controller->property("settingsSaving").toBool() && text("saveSettingsButton") == "保存中…" &&
                !item("settingsBackButton")->isEnabled() && !item("robotSpeedInput")->isEnabled(), "saving did not show progress and lock conflicting actions");
        QTest::qWait(170);
        controller->setProperty("settingsDelay", 0);
        require(settingsPage->property("dirty").toBool() && text("previewExposureInput") == "15000" && text("settingsFeedback").contains("只读目录"), "failed save discarded draft or hid backend error");
        controller->setProperty("settingsFailure", "");
        setText("exposureInput", "25000");
        setText("exposureInput2", "5000");
        setText("exposureInput3", "8500");
        setText("exposureInput4", "");
        setText("exposureInput5", "");
        click(item("saveSettingsButton"));
        require(!settingsPage->property("dirty").toBool() && controller->property("exposureList").toString() == "25000,5000,8500", "settings save sorted exposures or retained dirty draft");
        require(controller->property("robotSpeedMmS").toInt() == 1000 && text("robotSpeedInput") == "1000", "saved speed not reflected in input");
        require(controller->property("undistortionProjection").toString() == "square_pixels_v1",
                "production projection was not submitted when saving settings");
        require(controller->property("imageSaveFormat").toString() == "png",
                "image format draft was not submitted when saving settings");
        require(!controller->property("submittedCamera2Settings").toBool() &&
                controller->property("exposure2List").toString() == legacyExposure2List,
                "single mode submitted or rewrote saved camera2 settings");
        setText("exposureInput2", "25000");
        const int savedCalls = controller->property("settingsCalls").toInt();
        click(item("saveSettingsButton"));
        require(controller->property("settingsCalls").toInt() == savedCalls && text("settingsFeedback").contains("不同的正整数"), "duplicate exposure validation failed");
        setText("exposureInput2", "NaN");
        require(settingsPage->property("exposureError").toString().contains("不同的正整数"), "non-finite exposure accepted");
        click(item("settingsBackButton"));
        require(pageIs("settings"), "dirty settings left without confirmation");
        click(item("keepSettingsButton"));
        require(pageIs("settings") && settingsPage->property("dirty").toBool(), "continue editing lost draft");
        click(item("settingsBackButton"));
        click(item("discardSettingsButton"));
        require(pageIs("main"), "discard did not return to main");
        require(controller->property("previewVisible").toBool(), "returning to main did not resume preview processing");

        require(text("jointAxis0") == "1.13" && item("saveJointAnglesButton")->isEnabled(),
                "actual joints are unavailable");
        click(item("saveJointAnglesButton"));
        setText("pointNameInput", "待机");
        click(item("confirmPoseButton"));
        require(controller->property("savedJointPointName").toString() == "待机" &&
                !window->property("poseEditorOpen").toBool(), "joint save did not use the entered point name");
        click(item("importCoordinatesButton"));
        require(controller->property("coordinateDialogCalls").toInt() == 1, "joint JSON chooser missing");
        const QString plainPose = "1,2,3,4,5,6";
        require(QMetaObject::invokeMethod(controller.get(), "coordinatesImported",
                    Q_ARG(QString, plainPose), Q_ARG(QString, QString("unmarked")),
                    Q_ARG(QString, QString{}), Q_ARG(QString, QString{})), "cannot import unmarked pose");
        QTest::qWait(50);
        require(!item("manualMoveButton")->isEnabled(), "unmarked pose silently selected a reference frame");
        click(item("chooseFlange"));
        require(text("manualMoveButton") == "移动到目标法兰" && item("tcpAxis0")->property("readOnly").toBool()
                && controller->property("manualMoveCalls").toInt() == 0, "flange import moved or allowed silent editing");
        click(item("useCurrentPoseButton"));
        const QString preciseJoints = "7.123456789012345,-8,9,10,11,12";
        require(QMetaObject::invokeMethod(controller.get(), "coordinatesImported",
                    Q_ARG(QString, preciseJoints), Q_ARG(QString, QString("joint")),
                    Q_ARG(QString, QString{}), Q_ARG(QString, QString{})), "cannot import joint angles");
        require(text("jointTargetAxis0") == "目标 7.12" && text("jointAxis0") == "1.13" &&
                !teach->property("targetDraft").toBool() && controller->property("jointMoveCalls").toInt() == 0,
                "import changed actual readings or moved the robot");
        require(QMetaObject::invokeMethod(controller.get(), "coordinatesImported",
                    Q_ARG(QString, QString{}), Q_ARG(QString, QString{}),
                    Q_ARG(QString, QString{}), Q_ARG(QString, QString("无效的关节角文件"))), "cannot report joint import failure");
        require(!item("jointTargetAxis0")->isVisible() && !item("moveJointAnglesButton")->isEnabled() &&
                text("jointTargetSummary") == "无效的关节角文件", "failed import retained a stale joint target");
        require(QMetaObject::invokeMethod(controller.get(), "coordinatesImported",
                    Q_ARG(QString, preciseJoints), Q_ARG(QString, QString("joint")),
                    Q_ARG(QString, QString{}), Q_ARG(QString, QString{})), "cannot import joint angles again");
        controller->setProperty("jointTelemetryFresh", false);
        require(text("jointAxis0") == "—" && !item("moveJointAnglesButton")->isEnabled() && !item("saveJointAnglesButton")->isEnabled(),
                "stale joint telemetry permitted teaching");
        controller->setProperty("jointTelemetryFresh", true);
        item("moveJointAnglesButton")->forceActiveFocus();
        QTest::keyClick(window, Qt::Key_Return);
        QTest::keyClick(window, Qt::Key_Space);
        require(controller->property("jointMoveCalls").toInt() == 0, "keyboard activated joint movement");
        click(item("moveJointAnglesButton"));
        require(controller->property("jointMoveCalls").toInt() == 1 &&
                controller->property("lastJointTarget").toString() == preciseJoints &&
                !item("saveJointAnglesButton")->isEnabled() && !item("importCoordinatesButton")->isEnabled(),
                "joint move did not preserve precision or lock teaching controls");
        click(item("teachStopButton"));

        click(item("importCoordinatesButton"));
        require(controller->property("coordinateDialogCalls").toInt() == 2, "JSON chooser missing from main");
        require(QMetaObject::invokeMethod(controller.get(), "coordinatesImported", Q_ARG(QString, QString("7,8,9,10,11,12")), Q_ARG(QString, QString("tcp")), Q_ARG(QString, QString("fixture-tool")), Q_ARG(QString, QString{})), "cannot import legacy coordinates"); QTest::qWait(20);
        require(text("tcpAxis0").toDouble() == 7 && text("tcpAxis3").toDouble() == 11 && teach->property("feedback").toString().contains("fixture-tool"), "legacy axis import not converted into selected mode");
        const QString preciseJson = "7.123456789012345,8,9,10.123456789012345,11,12";
        require(QMetaObject::invokeMethod(controller.get(), "coordinatesImported", Q_ARG(QString, preciseJson), Q_ARG(QString, QString("tcp")), Q_ARG(QString, QString("fixture-tool")), Q_ARG(QString, QString{})), "cannot import precise coordinates"); QTest::qWait(20);
        require(teach->property("targetText").toString().split(',').front() == "7.123456789012345", "JSON import rounded away source double precision");
        const auto importedTarget = teach->property("targetText");
        for (const auto size : {QSize(760,600), initialSize}) {
            window->resize(size); QTest::qWait(100);
            require(teach->property("targetText") == importedTarget && item("tcpAxis0")->property("readOnly").toBool() &&
                    !item("jog0Plus")->isEnabled() && controller->property("manualMoveCalls").toInt() == 0,
                    "changing layout lost the imported target or enabled jogging");
        }
        setText("manualLinearSpeedInput", "12"); setText("manualAngularSpeedInput", "7.5");
        item("manualMoveButton")->forceActiveFocus(); QTest::keyClick(window, Qt::Key_Return); QTest::keyClick(window, Qt::Key_Space);
        require(controller->property("manualMoveCalls").toInt() == 0, "keyboard activated explicit target movement");
        click(item("manualMoveButton"));
        require(controller->property("manualLinearSpeedMmS").toDouble() == 12 && controller->property("manualAngularSpeedDegS").toDouble() == 7.5, "explicit target move did not commit visible manual speeds");
        require(controller->property("manualMoveCalls").toInt() == 1 && !item("tcpAxis0")->isEnabled() && !item("tcpSelector")->isEnabled(), "manual move did not lock controls");
        controller->setProperty("motionFault", true); controller->setProperty("collectionBusy", false); controller->setProperty("manualMoveActive", false); QTest::qWait(20);
        require(text("teachStopButton") == "重试停止" && !item("settingsButton")->isEnabled(), "fault released teaching locks");
        click(item("teachStopButton"));
        require(!window->close(), "window closed before stop confirmed");
        controller->setProperty("motionFault", false); QTest::qWait(20);
        const auto previousUndistortion = controller->property("undistortionEnabled");
        controller->setProperty("undistortionEnabled", false);
        click(item("configuredModeButton"));
        if (argc > 7) require(screenshot(argv[7]), "configured screenshot failed");
        require(text("configuredPointSummary") == "20 个点位" && !item("ninePointPlan")->isVisible() &&
                !item("saveRaw")->isEnabled() && !item("saveRaw")->property("checked").toBool(),
                "configured mode did not show the point count and default RAW state");
        QTest::keyClick(window, Qt::Key_Space);
        require(controller->property("configuredPointCalls").toInt() == 0, "capture shortcut started configured motion");
        controller->setProperty("undistortionEnabled", true);
        controller->setProperty("axesMode", 1);
        QTest::qWait(20);
        click(item("configuredCaptureButton"));
        require(controller->property("configuredPointCalls").toInt() == 0 &&
                controller->property("submittedRevision") == "plan0" && item("configuredChangedNotice")->isVisible() &&
                text("configuredHeader0") == "X mm" && text("configuredHeader1") == "Ry °" &&
                text("configuredHeader2") == "Rz °", "changed configuration was run or axes were not refreshed");
        if (argc > 8) require(screenshot(argv[8]), "table screenshot failed");
        controller->setProperty("axesMode", 2);
        click(item("reloadConfiguredPoints"));
        require(!item("configuredChangedNotice")->isVisible() && item("configuredGrid")->property("count").toInt() == 20,
                "reloaded point preview was truncated or stale");
        if (argc > 9) require(screenshot(argv[9]), "six-axis screenshot failed");
        const auto normalSize = window->size();
        window->resize(760,600);
        QTest::qWait(100);
        require(item("configuredGrid")->height() >= 52 &&
                bounds(item("mainControls")).contains(bounds(item("configuredGrid"))) &&
                bounds(item("configuredGrid")).bottom() <= bounds(item("saveRaw")).top(),
                "compact point preview clipped or covered capture controls");
        click(item("configuredCaptureButton"));
        require(controller->property("configuredPointCalls").toInt() == 1 &&
                !controller->property("configuredSaveOriginal").toBool() && !item("saveRaw")->isEnabled(),
                "unchecked RAW setting did not reach the configured capture or was editable during motion");
        controller->setProperty("ninePointProgress", "第 20/20 点 · p21 · 正在采集及保存");
        require(QTest::qWaitFor([&] {
            auto* last = findVisual(window->contentItem(), "configuredPoint19");
            return last && last->property("active").toBool() &&
                   bounds(item("configuredGrid")).adjusted(-1,-1,1,1).contains(bounds(last));
        }, 1000), "configured preview failed to follow the current point past the first screen");
        if (argc > 10) require(screenshot(argv[10]), "current point screenshot failed");
        controller->setProperty("ninePointProgress", "已保存 20/20 · 返回基准位");
        QTest::qWait(20);
        require(!item("configuredPoint19")->property("active").toBool(), "return phase left a point active");
        click(item("stopButton"));
        controller->setProperty("ninePointProgress", "");
        window->resize(normalSize);
        QTest::qWait(100);
        click(item("saveRaw"));
        click(item("configuredCaptureButton"));
        require(controller->property("configuredPointCalls").toInt() == 2 &&
                controller->property("configuredSaveOriginal").toBool(), "checked RAW setting did not reach configured capture");
        click(item("stopButton"));
        controller->setProperty("undistortionEnabled", previousUndistortion);
        click(item("ninePointModeButton"));
        const QStringList defaults{"0", "+15", "-15", "-20", "0", "+20", "+15", "-15", "0"};
        const QStringList angles{"1.25", "2.5", "-3.75", "-10", "0.1", "10", "7.5", "-15", "0.01"};
        for (int point = 0; point < 9; ++point) {
            const auto name = "ninePointAngle" + std::to_string(point);
            require(text(name.c_str()) == defaults[point], "nine-point default angle differs from requested order");
            for (const QString& invalid : {QString(), QString("21"), QString("nan"), QString("0.001")}) {
                setText(name.c_str(), invalid);
                require(!item("ninePointButton")->isEnabled(), "invalid angle did not prevent collection");
            }
            setText(name.c_str(), angles[point]);
        }
        click(item("singleModeButton")); click(item("ninePointModeButton"));
        for (int point = 0; point < 9; ++point)
            require(text(("ninePointAngle" + std::to_string(point)).c_str()) == angles[point], "mode change discarded edited angles");
        item("ninePointAngle0")->forceActiveFocus();
        QTest::keyClick(window, Qt::Key_Return); QTest::qWait(10);
        require(controller->property("ninePointCalls").toInt() == 0, "editing angles triggered robot collection");
        setText("ninePointOffsetXInput", "40"); setText("ninePointOffsetYInput", "40");
        require(!item("ninePointButton")->isEnabled() && item("ninePointOffsetError")->isVisible(), "unsafe diagonal offset allowed");
        setText("ninePointOffsetXInput", "7.5"); setText("ninePointOffsetYInput", "12.5");
        click(item("ninePointButton"));
        require(controller->property("lastNinePointX").toDouble() == 7.5 && controller->property("lastNinePointY").toDouble() == 12.5, "nine-point offsets not passed");
        const auto submitted = controller->property("lastNinePointAngles").toList();
        require(submitted.size() == 9, "not all nine edited angles were submitted");
        for (int point = 0; point < 9; ++point) {
            require(submitted[point].toDouble() == angles[point].toDouble(), "collector used defaults instead of edited angles");
            require(!item(("ninePointAngle" + std::to_string(point)).c_str())->isEnabled(), "angle editor remained enabled during capture");
        }
        require(!item("openCameraButton")->isEnabled() && !item("connectRobotButton")->isEnabled() && item("stopButton")->isEnabled(), "nine-point operation left connections enabled");
        // Verify progress bar does not falsely reach 100% before nine-point completion
        controller->setProperty("ninePointProgress", "第 9/9 点 · X+ / Y− · 欧拉 Rz 0° · 移动及稳定等待"); QTest::qWait(10);
        require(window->property("progressRatio").toDouble() < 0.99 && !window->property("progressFinished").toBool(),
                "progress reached 100% while moving to point 9");
        controller->setProperty("ninePointProgress", "第 9/9 点 · X+ / Y− · 正在采集及保存"); QTest::qWait(10);
        require(window->property("progressRatio").toDouble() < 0.99 && !window->property("progressFinished").toBool(),
                "progress reached 100% while capturing point 9");
        controller->setProperty("ninePointProgress", "已保存 9/9 · 返回基准位"); QTest::qWait(10);
        const double returningRatio = window->property("progressRatio").toDouble();
        require(returningRatio >= 0.89 && returningRatio < 0.99 && !window->property("progressFinished").toBool(),
                "progress reached 100% while returning to origin");
        controller->setProperty("ninePointProgress", "正在停止自动采图…"); QTest::qWait(10);
        require(qAbs(window->property("progressRatio").toDouble() - returningRatio) < 0.001,
                "stopping capture jumped progress backwards");
        controller->setProperty("motionFault", true); controller->setProperty("collectionBusy", false); QTest::qWait(10);
        require(text("stopButton") == "重试停止" && !item("settingsButton")->isEnabled(), "main fault did not preserve stop/connection lock");
        controller->setProperty("motionFault", false); QTest::qWait(10);
        controller->setProperty("ninePointProgress", "九点采集停止 · 已保存 9/9：返回失败；未继续移动"); QTest::qWait(10);
        require(window->property("progressRatio").toDouble() < 0.99 && !window->property("progressFinished").toBool(),
                "stopped nine-point run displayed 100% finished");
        controller->setProperty("ninePointProgress", "九点采集完成 · 已保存 9/9，已回到基准位"); QTest::qWait(10);
        require(window->property("progressRatio").toDouble() == 1.0 && window->property("progressFinished").toBool(),
                "completed nine-point run did not reach 100%");

        // Dual-camera mode toggle, one-click preview switching (button + Tab) & cam2 settings
        click(item("singleModeButton"));
        require(!window->property("progressFinished").toBool() && !text("ninePointProgress").contains("9/9"),
                "changing capture mode left the previous plan's progress on screen");
        click(item("openCameraButton")); // disconnect first
        require(!controller->property("cameraOpened").toBool(), "disconnect before dual switch failed");
        click(item("dualCameraModeButton"));
        require(controller->property("dualCameraMode").toBool(), "dual camera mode toggle failed");
        click(item("openCameraButton"));
        require(controller->property("dualCameraReady").toBool() && !item("dualCameraModeButton")->isEnabled(),
                "connected dual mode did not lock mode switch or become ready");
        require(item("previewCam1Button")->isVisible() && item("previewCam2Button")->isVisible(),
                "dual preview switcher buttons hidden");
        require(item("saveRaw")->isVisible() && !item("saveRaw")->property("checked").toBool() &&
                !item("saveRaw")->isEnabled(), "dual RAW should default off and require correction");
        controller->setProperty("undistortion2Enabled", true);
        click(item("saveRaw"));
        click(item("captureButton"));
        require(controller->property("dualShotRaw").toBool(), "dual shutter omitted RAW");
        controller->setProperty("dualShotRaw", false);
        window->contentItem()->forceActiveFocus();
        QTest::keyClick(window, Qt::Key_S);
        QTest::qWait(20);
        require(controller->property("dualShotRaw").toBool(), "dual keyboard capture omitted RAW");
        click(item("ninePointModeButton"));
        controller->setProperty("dualShotRaw", false);
        click(item("ninePointButton"));
        require(controller->property("dualShotRaw").toBool() && !item("saveRaw")->isEnabled(),
                "dual nine-point RAW missing or editable during capture");
        click(item("stopButton"));
        click(item("configuredModeButton"));
        require(item("saveRaw")->isVisible() && item("saveRaw")->property("checked").toBool(),
                "dual configured mode lost RAW selection");
        click(item("singleModeButton"));
        controller->setProperty("undistortion2Enabled", false);
        controller->setProperty("ninePointProgress", "");
        auto* crosshairToggleItem = item("crosshairToggle");
        auto* crosshair = item("previewCrosshair");
        const auto checkCrosshair = [&](bool shown) {
            return crosshairToggleItem->isEnabled() && crosshairToggleItem->property("checked").toBool() == shown &&
                   crosshair->isVisible() == shown && bounds(crosshair) == bounds(imageArea);
        };
        require(text("frameMetadata").contains("相机 1") && item("previewDirectionGizmo")->isVisible() && checkCrosshair(true),
                "cam1 dual preview missing label, direction gizmo, or active crosshair switch");
        click(item("previewCam2Button"));
        require(controller->property("activePreviewCamera").toInt() == 2 &&
                text("frameMetadata").contains("相机 2") && !item("previewDirectionGizmo")->isVisible() &&
                checkCrosshair(true), "cam2 missing crosshair or showing cam1 direction gizmo");
        invoke("frameCleared");
        require(!crosshair->isVisible() && crosshairToggleItem->property("checked").toBool(),
                "clearing cam2 frame should hide the overlay without changing the switch");
        invoke("frameUpdated");
        require(checkCrosshair(true), "cam2 crosshair did not return with the frame");
        const auto originalArea = bounds(imageArea);
        click(item("expandPreview"));
        require(QTest::qWaitFor([&] {
            return !teach->isVisible() && !item("mainControls")->isVisible() && !item("tcpSelector")->isVisible() &&
                   bounds(imageArea).width() > originalArea.width() && item("previewCam2Button")->isVisible();
        }, 1000), "expanding the dual preview left side controls over the image");
        layoutShot("dual-expanded");
        require(checkCrosshair(true), "expanded cam2 preview lost its crosshair");
        click(crosshairToggleItem);
        require(checkCrosshair(false), "cam2 crosshair did not turn off");
        click(item("previewCam1Button"));
        require(controller->property("activePreviewCamera").toInt() == 1 && checkCrosshair(true),
                "turning off cam2 crosshair affected cam1");
        click(item("previewCam2Button"));
        click(item("expandPreview"));
        require(QTest::qWaitFor([&] {
            return bounds(imageArea) == originalArea && item("tcpSelector")->isVisible() &&
                   controller->property("activePreviewCamera").toInt() == 2 && checkCrosshair(false);
        }, 1000), "restoring the layout changed the camera or crosshair state");
        click(crosshairToggleItem);
        require(checkCrosshair(true), "cam2 crosshair did not turn back on");
        QTest::mouseMove(window, crosshairToggleItem->mapToScene(QPointF(crosshairToggleItem->width() / 2, crosshairToggleItem->height() / 2)).toPoint());
        QTest::qWait(20);
        require(item("crosshairControl")->isEnabled() && item("crosshairControl")->property("hoveredForTooltip").toBool(),
                "cam2 crosshair switch did not trigger hover tooltip");
        QTest::mouseMove(window, QPoint(1, 1)); QTest::qWait(10);
        window->contentItem()->forceActiveFocus();
        QTest::keyClick(window, Qt::Key_Tab); QTest::qWait(20);
        require(controller->property("activePreviewCamera").toInt() == 1 &&
                text("frameMetadata").contains("相机 1") && item("previewDirectionGizmo")->isVisible() &&
                checkCrosshair(true),
                "Tab shortcut did not restore cam1 crosshair switch and gizmo");
        click(item("settingsButton"));
        click(item("settingsTab0"));
        click(item("settingsCam2SubTab"));
        require(item("camera2IpInput")->isVisible() && !item("camera2IpInput")->isEnabled() && !item("camera2GainInput")->isEnabled(),
                "connected camera2 settings were editable");
        click(item("settingsTab1"));
        click(item("undistortion2Button"));
        require(controller->property("undistortion2Enabled").toBool(), "cam2 undistortion button did not toggle");
        require(item("preview2ExposureInput")->isVisible() && item("exposure2Input")->isVisible() &&
                text("exposure2Input") == "5000" && text("exposure2Input2") == "5000",
                "dual mode did not restore the saved camera2 settings");
        setText("preview2ExposureInput", "13000");
        const int dualSettingsCalls = controller->property("settingsCalls").toInt();
        click(item("saveSettingsButton"));
        require(controller->property("settingsCalls").toInt() == dualSettingsCalls &&
                text("settingsFeedback").contains("相机 2") && text("settingsFeedback").contains("不同的正整数"),
                "dual mode did not validate the camera2 exposure sequence");
        setText("exposure2Input2", "8500");
        click(item("saveSettingsButton"));
        require(controller->property("settingsCalls").toInt() == dualSettingsCalls + 1 &&
                controller->property("submittedCamera2Settings").toBool() &&
                controller->property("camera2ExposureUs").toInt() == 13000 &&
                controller->property("exposure2List").toString() == "5000,8500" &&
                !settingsPage->property("dirty").toBool(), "dual mode did not save the corrected camera2 settings");
        click(item("settingsBackButton"));
        click(item("openCameraButton")); // disconnect and restore single mode for baseline checks
        click(item("singleCameraModeButton"));
        click(item("settingsButton"));
        click(item("settingsTab0"));
        require(item("cameraIpInput")->isVisible() && !item("settingsCam2SubTab")->isVisible() &&
                !item("camera2IpInput")->isVisible(), "single mode retained the camera2 device sub-tab");
        click(item("settingsBackButton"));
        click(item("openCameraButton"));
        // Verify viewfinder quick undistortion and crosshair controls
        controller->setProperty("undistortionReady", true); QTest::qWait(10);
        require(item("quickUndistortButton")->isEnabled(), "quick undistortion toggle disabled when ready");
        click(item("quickUndistortButton"));
        require(controller->property("undistortionEnabled").toBool(), "quick undistortion toggle did not enable undistortion");
        click(item("quickUndistortButton"));
        require(!controller->property("undistortionEnabled").toBool(), "quick undistortion toggle did not disable undistortion");
        controller->setProperty("undistortionReady", false); QTest::qWait(10);
        require(window->property("showCrosshair").toBool(), "crosshair should default visible");
        click(item("crosshairToggle"));
        require(!window->property("showCrosshair").toBool(), "crosshair toggle did not hide crosshair");
        click(item("crosshairToggle"));
        require(window->property("showCrosshair").toBool(), "crosshair toggle did not restore crosshair");
        click(item("ninePointModeButton"));

        struct LayoutCase { QSize size; bool wide; bool checkSettings = false; };
        const LayoutCase layouts[]{
            {{2560,1506}, true, true}, {{1920,1080}, true, true}, {{1366,768}, true}, {{1280,720}, true, true},
            {{1260,720}, true}, {{1280,719}, false}, {{1280,1080}, false},
            {{1280,850}, true, true}, {{1280,800}, true, true}, {{1024,740}, false, true}, {{760,600}, false, true}
        };
        for (const auto& layout : layouts) {
            const auto size = layout.size;
            const bool wide = layout.wide;
            window->resize(size);
            // Qt can deliver the new height and width in separate frames on Windows.
            // Wait for the outer layout before comparing any of its child rectangles.
            require(QTest::qWaitFor([&] {
                const int gap = window->property("gap").toInt();
                const auto deck = bounds(teach);
                return window->size() == size && qAbs(deck.right() + gap - size.width()) <= 1 &&
                       qAbs(deck.bottom() + gap - size.height()) <= 1 &&
                       (!wide || qAbs(item("cameraControls")->width() - window->property("railWidth").toInt()) <= 1);
            }, 1500), "main layout did not settle after resizing");
            QTest::qWait(50);
            const QRectF viewport(0,0,size.width(),size.height());
            require(wide == window->property("wideLayout").toBool(), "unexpected layout at a supported screen size");
            const auto image = bounds(imageArea);
            const auto left = bounds(item("mainControls"));
            const auto center = bounds(item("mainRightColumn"));
            const auto right = bounds(wide ? item("teachRail") : teach);
            auto checkControls = [&](QRectF region, std::initializer_list<const char*> names) {
                for (const auto* name : names) {
                    auto* control = item(name);
                    const auto rect = bounds(control);
                    if (!control->isVisible() || rect.isEmpty() || !viewport.contains(rect) ||
                        !region.adjusted(-1,-1,1,1).contains(rect)) {
                        std::cerr << name << " at " << viewport.width() << 'x' << viewport.height() << '\n';
                        throw std::runtime_error("action hidden, clipped or outside its panel");
                    }
                }
            };
            checkControls(viewport, {"openCameraButton", "connectRobotButton", "settingsButton", "tcpTeachCard"});
            checkControls(left, {"ninePointPlan", "ninePointButton", "operationBrief"});
            checkControls(wide ? bounds(item("cameraControls")) : center,
                          {"previewButton", "expandPreview", "quickUndistortButton", "crosshairToggle", "previewDirectionX", "previewDirectionY"});
            checkControls(right, {"tcpSelector", "manualLinearSpeedInput", "manualAngularSpeedInput",
                                  "savePoseButton", "copyPoseButton", "saveJointAnglesButton", "importCoordinatesButton"});
            checkControls(bounds(teach), {"tcpAxis0", "tcpAxis5", "jointAxis0", "jointAxis5", "jog0Minus", "jog5Plus",
                                          "manualMoveButton", "moveJointAnglesButton", "teachStopButton"});
            require(image.height() >= 160, "preview too small");
            require(!bounds(item("ninePointButton")).intersects(bounds(item("tcpSelector"))), "capture overlaps TCP selector");
            if (wide) {
                const auto rail = bounds(item("captureRail"));
                require(rail.right() <= image.left() && image.right() <= right.left() &&
                        qAbs(rail.width() - right.width()) <= 1 && qAbs(rail.bottom() - center.bottom()) <= 1 &&
                        qAbs(right.bottom() - center.bottom()) <= 1 && center.bottom() <= bounds(teach).top() &&
                        left.bottom() <= bounds(item("cameraControls")).top(), "preview and side rails overlap or are misaligned");
                require(!bounds(item("teachStopButton")).intersects(bounds(item("manualMoveButton"))) &&
                        !bounds(item("teachStopButton")).intersects(bounds(item("moveJointAnglesButton"))),
                        "stop button overlaps a move action");
            } else {
                require(qAbs(left.bottom() - center.bottom()) < 1, "main columns not bottom aligned");
                require(bounds(item("previewButton")).bottom() <= image.top() + 1, "preview control not docked in viewfinder toolbar");
            }
            require(!bounds(item("previewButton")).intersects(bounds(item("quickUndistortButton"))), "viewfinder controls overlap");
            require(!bounds(item("quickUndistortButton")).intersects(bounds(item("previewDirectionX"))), "viewfinder controls overlap direction selector");
            require(bounds(item("ninePointButton")).bottom() < bounds(item("operationBrief")).top(), "primary button overlaps operation brief");
            require(item("tcpTeachCard")->height() <= 243, "teaching card exceeds its reserved height");
            require(qAbs(bounds(item("tcpAxis0")).top() - bounds(item("tcpAxis5")).top()) < 1 &&
                    qAbs(bounds(item("jointAxis0")).top() - bounds(item("jointAxis5")).top()) < 1 &&
                    bounds(item("tcpAxis0")).bottom() < bounds(item("jointAxis0")).top(),
                    "TCP axes and actual joint angles must each share one visible row");
            require(bounds(item("tcpAxis0")).width() >= 32 && bounds(item("tcpAxis0")).height() >= 25, "target field unreadable");
            require(!bounds(item("saveJointAnglesButton")).intersects(bounds(item("importCoordinatesButton"))) &&
                    !bounds(item("importCoordinatesButton")).intersects(bounds(item("moveJointAnglesButton"))),
                    "joint actions overlap at supported size");
            layoutShot(QString("nine-%1x%2").arg(size.width()).arg(size.height()));
            if (size == QSize(2560,1506)) {
                auto* camera = item("cameraImage");
                const double w = camera->property("paintedWidth").toDouble();
                const double h = camera->property("paintedHeight").toDouble();
                require(camera->isVisible() && w >= 1534 && h >= 1158 && w <= image.width()+1 && h <= image.height()+1 &&
                        qAbs(w - 4*h/3) < 2, "large-screen preview shrunk, stretched or cropped the 4:3 frame");
                require(item("tcpAxis0")->property("font").value<QFont>().pixelSize() >= 26 &&
                        item("jointAxis0")->property("font").value<QFont>().pixelSize() >= 22 &&
                        item("jog0Plus")->width() >= 56 && item("jog0Plus")->height() >= 56 &&
                        item("ninePointButton")->height() >= 68, "large-screen readouts and actions did not scale up");
                const auto shutter = bounds(item("ninePointButton"));
                click(item("singleModeButton"));
                require(bounds(item("captureButton")) == shutter, "shutter moved in single mode");
                layoutShot("single-2560x1506");
                click(item("configuredModeButton"));
                require(bounds(item("configuredCaptureButton")) == shutter &&
                        bounds(item("configuredGrid")).bottom() <= bounds(item("saveRaw")).top() &&
                        bounds(item("saveRaw")).bottom() <= shutter.top(), "configured list displaced the shutter");
                layoutShot("configured-2560x1506");
                click(item("ninePointModeButton"));
            }
            editAxis(0, "123.45");
            auto* actualPose = item("actualPoseWhileEditing");
            // Showing the draft summary can require another Qt Quick polish pass.
            require(QTest::qWaitFor([&] {
                return actualPose->isVisible() && viewport.contains(bounds(actualPose)) &&
                       bounds(teach).adjusted(-1,-1,1,1).contains(bounds(actualPose));
            }, 1000), "draft actual pose clipped or outside teaching card");
            require(!bounds(item("actualPoseWhileEditing")).intersects(bounds(item("manualMoveButton"))), "draft actual pose overlaps move button");
            require(viewport.contains(bounds(item("previewButton"))), "draft pushed preview button outside viewport");
            if (argc > 6 && size == QSize(760,600)) require(screenshot(argv[6]), "draft screenshot failed");
            click(item("useCurrentPoseButton"));
            if (argc > 1 && size == QSize(1280,850)) require(screenshot(argv[1]), "main screenshot failed");
            if (argc > 4 && size == QSize(760,600)) require(screenshot(argv[4]), "compact screenshot failed");
            if (size == QSize(760,600)) {
                const auto previousTcps = controller->property("tcpNames");
                const auto previousSelected = controller->property("selectedTcp");
                controller->setProperty("tcpNames", QStringList{"夹具探针_长头_A", "夹具探针_长头_B"});
                controller->setProperty("selectedTcp", "夹具探针_长头_A"); QTest::qWait(10);
                auto* selector = item("tcpSelector");
                auto* popup = selector->property("popup").value<QObject*>();
                require(popup && QMetaObject::invokeMethod(popup, "open"), "cannot open TCP selector popup");
                QTest::qWait(30);
                auto* listView = popup->property("contentItem").value<QQuickItem*>();
                require(listView && listView->width() >= 180, "TCP selector popup did not widen for narrow window");
                QQuickItem* firstDelegate = nullptr;
                for (auto* child : listView->childItems()) {
                    for (auto* itemChild : child->childItems()) {
                        if (itemChild->width() > 0 && itemChild->property("text").toString().contains("夹具探针")) {
                            firstDelegate = itemChild;
                            break;
                        }
                    }
                    if (firstDelegate) break;
                }
                require(firstDelegate && firstDelegate->width() >= 180, "TCP selector delegate truncated to narrow control width");
                QMetaObject::invokeMethod(popup, "close"); QTest::qWait(20);
                controller->setProperty("tcpNames", previousTcps);
                controller->setProperty("selectedTcp", previousSelected); QTest::qWait(10);
            }
            if (!layout.checkSettings) continue;
            click(item("settingsButton"));
            auto* leftCard = item("settingsLeftCard");
            auto* rightCard = item("settingsRightCard");
            auto* cardPair = leftCard->parentItem();
            require(cardPair && rightCard->parentItem() == cardPair, "settings cards do not share a container");
            const qreal settledCardHeight = leftCard->height();
            for (int tab = 0; tab < 3; ++tab) {
                auto firstFrameGeometry = std::make_shared<std::vector<QRectF>>();
                const QPointer<QQuickItem> leftGuard(leftCard), rightGuard(rightCard);
                const auto firstFrameConnection = QObject::connect(window, &QQuickWindow::frameSwapped, window,
                    [firstFrameGeometry, leftGuard, rightGuard, bounds] {
                        if (firstFrameGeometry->empty() && leftGuard && rightGuard) {
                            firstFrameGeometry->push_back(bounds(leftGuard));
                            firstFrameGeometry->push_back(bounds(rightGuard));
                        }
                    });
                QSignalSpy firstFrame(window, &QQuickWindow::frameSwapped);
                click(item(("settingsTab" + std::to_string(tab)).c_str()));
                if (firstFrame.count() == 0) { window->update(); require(firstFrame.wait(2000), "settings tab did not render a frame"); }
                QCoreApplication::processEvents();
                QObject::disconnect(firstFrameConnection);
                require(firstFrameGeometry->size() == 2, "settings first-frame geometry was not captured");
                QSignalSpy settledFrame(window, &QQuickWindow::frameSwapped);
                window->update();
                require(settledFrame.wait(2000), "settings settled frame was not rendered");
                require(firstFrameGeometry->at(0) == bounds(leftCard) && firstFrameGeometry->at(1) == bounds(rightCard),
                        "settings cards changed geometry after their first rendered frame");
                require(viewport.contains(bounds(item("saveSettingsButton"))) && viewport.contains(bounds(item("settingsFooter"))), "settings footer clipped");
                const auto tabs = bounds(item("settingsTab0")).united(bounds(item("settingsTab2")));
                require(qAbs(tabs.center().x() - viewport.center().x()) <= 1 &&
                        bounds(item("settingsBackButton")).right() < tabs.left(), "settings tabs are off-center or overlap navigation");
                require(qAbs(leftCard->height() - rightCard->height()) < 1 && qAbs(leftCard->y() - rightCard->y()) < 1,
                        "settings cards are not equal height and aligned");
                require(qAbs(leftCard->height() - settledCardHeight) < 1, "settings tab changed the shared card height");
                const auto cards = bounds(leftCard).united(bounds(rightCard));
                const auto content = bounds(cardPair->parentItem());
                if (size.width() >= 1920) {
                    require(cards.width() >= size.width() * 0.78 && cards.height() >= size.height() * 0.48 &&
                            bounds(item("settingsScroll")).contains(cards), "large settings cards too small or clipped");
                    const auto field = item(tab == 0 ? "robotSpeedInput" : tab == 1 ? "exposureInput" : "imageSaveFormatSelector");
                    require(field->height() >= 54 && field->property("font").value<QFont>().pixelSize() >= 18 &&
                            item("saveSettingsButton")->height() >= 48, "settings controls did not grow with their cards");
                }
                layoutShot(QString("settings-%1-%2x%3").arg(tab).arg(size.width()).arg(size.height()));
                require(qAbs(cards.center().x() - content.center().x()) <= 1 && qAbs(cards.center().y() - content.center().y()) <= 1,
                        "settings cards are not centered in their scrolling content");
                require(bounds(leftCard).right() < bounds(rightCard).left(), "settings cards overlap");
                for (auto* card : {leftCard, rightCard}) {
                    const auto cardBounds = bounds(card).adjusted(-1, -1, 1, 1);
                    std::function<void(QQuickItem*)> checkContent = [&](QQuickItem* parent) {
                        for (auto* child : parent->childItems()) {
                            if (!child->isVisible()) continue;
                            if (child->width() > 0 && child->height() > 0) {
                                if (!cardBounds.contains(bounds(child)))
                                    std::cerr << "settings content " << child->objectName().toStdString() << " overflows card on tab " << tab
                                              << " at " << size.width() << "x" << size.height() << '\n';
                                require(cardBounds.contains(bounds(child)), "settings content overflows its card");
                            }
                            checkContent(child);
                        }
                    };
                    checkContent(card);
                }
                require(!controller->property("previewVisible").toBool(), "settings layout change resumed hidden preview");
                if (tab == 2) { click(item("diagnosticFolderButton")); require(controller->property("diagnosticsOpened").toBool(), "log directory unavailable"); }
            }
            if (argc > 2 && size == QSize(1280,850)) { click(item("settingsTab1")); require(screenshot(argv[2]), "settings screenshot failed"); }
            if (argc > 5 && size == QSize(760,600)) { click(item("settingsTab1")); require(screenshot(argv[5]), "compact settings screenshot failed"); }
            click(item("settingsBackButton"));
        }
        window->hide(); QTest::qWait(20);
        require(!controller->property("previewVisible").toBool(), "hidden window still processes preview");
        const auto layoutProblems = layoutWarningCapture.warnings();
        for (const auto& warning : layoutProblems) std::cerr << "unexpected layout warning: " << warning.toStdString() << '\n';
        require(layoutProblems.isEmpty(), "QML reported a binding or layout polish loop");
        std::cout << "Collection teaching leases, frozen targets, imports, angle modes, preview annotations, nine point preservation, settings and responsive layouts passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

#include "test_collection_ui.moc"
