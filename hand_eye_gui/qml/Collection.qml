import QtQuick 2.15
import QtQuick.Window 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."
ApplicationWindow {
    id: root
    visible: true; width: 1280; height: 850; minimumWidth: 760; minimumHeight: 600
    title: "COLLECT · 图像采集 · " + appVersion
    color: Theme.bg; font.family: Theme.sans; font.pixelSize: Theme.body
    property var controller: collectionController
    property string page: "main"
    property bool expandedPreview: false
    // Size in Qt logical pixels. Narrow windows keep the preview toolbars.
    readonly property bool wideLayout: width >= 1260 && height >= 720 && width >= height * 1.22
    readonly property bool railsVisible: wideLayout && !expandedPreview
    readonly property real uiScale: Math.max(0.55, Math.min(1.25, width / 2560, height / 1506))
    readonly property int gap: wideLayout ? Math.max(8, Math.round(14 * uiScale)) : compact ? 8 : 12
    readonly property int headFont: wideLayout ? Math.max(14, Math.round(20 * uiScale)) : Theme.meta
    readonly property int headButton: wideLayout ? Math.max(34, Math.round(48 * uiScale)) : 32
    readonly property int headerHeight: wideLayout ? Math.max(50, Math.round(68 * uiScale)) : 54
    readonly property int deckSpace: height - headerHeight - 3 * gap
    readonly property int frameWidth: activeCam === 2 ? controller.camera2ActualWidth : controller.cameraActualWidth
    readonly property int frameHeight: activeCam === 2 ? controller.camera2ActualHeight : controller.cameraActualHeight
    readonly property int railWidth: {
        if (!wideLayout) return width < 920 ? 222 : Math.min(300, Math.max(244, width * 0.24))
        // Keep the deck stable while editing a target. Leave room for both rails
        // even when the camera frame is wider than the window.
        const aspect = frameWidth > 0 && frameHeight > 0 ? frameWidth / frameHeight : 4 / 3
        const available = deckSpace - teach.baseHeight - 2
        const spare = width - 4 * gap - 2 - available * aspect
        return Math.round(Math.max(240, 370 * uiScale, Math.min(spare / 2, width * 0.22, 540 * uiScale)))
    }
    property string captureMode: "single"
    readonly property bool ninePointMode: captureMode === "nine"
    readonly property bool configuredPointMode: captureMode === "configured"
    readonly property bool dualMode: controller.dualCameraMode
    readonly property int activeCam: dualMode ? controller.activePreviewCamera : 1
    property bool poseEditorOpen: false
    readonly property bool busy: controller.collectionBusy || controller.manualMoveActive || controller.jogActive || controller.motionFault
    readonly property bool anyCameraOpen: controller.cameraOpened || controller.camera2Opened
    readonly property bool camerasHealthy: dualMode ? (controller.cameraOpened && controller.camera2Opened && controller.camera1Healthy && controller.camera2Healthy)
                                                    : (controller.cameraOpened && (!controller.previewActive || controller.camera1Healthy))
    readonly property bool ready: dualMode ? controller.dualCameraReady && !busy
                                           : controller.cameraOpened && controller.previewActive && !busy
    readonly property bool compact: width < 960 || height < 680
    readonly property bool tcpReady: controller.robotConnected && controller.selectedTcp !== ""
    readonly property bool editing: activeFocusItem !== null && (activeFocusItem.cursorPosition !== undefined || activeFocusItem.hasOwnProperty("currentIndex"))
    readonly property bool shortcutReady: !meter.visible && page === "main" && ready && captureMode === "single" && !editing && !poseEditorOpen && !teach.choosing && !teach.jointTargetPending && !teach.targetDraft && !teach.jogHeld && !teach.tcpSelectorActive
    readonly property bool switchShortcutReady: !meter.visible && !meterStage && page === "main" && dualMode && !editing && !poseEditorOpen && !teach.choosing && !teach.jointTargetPending && !teach.targetDraft && !teach.jogHeld && !teach.tcpSelectorActive
    readonly property bool activeUndistortEnabled: (dualMode && activeCam === 2) ? controller.undistortion2Enabled : controller.undistortionEnabled
    readonly property bool activeUndistortReady: (dualMode && activeCam === 2)
        ? (controller.camera2Opened && (controller.undistortion2Ready || controller.undistortion2Enabled))
        : (controller.cameraOpened && (controller.undistortionReady || controller.undistortionEnabled))
    readonly property string activeUndistortStatus: (dualMode && activeCam === 2) ? controller.undistortion2Status : controller.undistortionStatus
    property bool showCrosshair1: true
    property bool showCrosshair2: true
    readonly property bool showCrosshair: activeCam === 2 ? showCrosshair2 : showCrosshair1
    // A finished plan should not mark a different capture mode as completed.
    readonly property string reportedProgress: controller.ninePointProgress || ""
    property string progressText: ""
    onReportedProgressChanged: progressText = reportedProgress
    onCaptureModeChanged: progressText = ""
    readonly property var pointStageMatch: /第\s*(\d+)\s*\/\s*(\d+)\s*点/.exec(progressText)
    readonly property var savedStageMatch: /已保存\s*(\d+)\s*\/\s*(\d+)/.exec(progressText)
    readonly property int progressTotal: pointStageMatch ? Number(pointStageMatch[2]) : savedStageMatch ? Number(savedStageMatch[2]) : 0
    readonly property int activeStep: pointStageMatch ? Number(pointStageMatch[1]) : 0
    readonly property int completedSteps: pointStageMatch ? Math.max(0, Number(pointStageMatch[1]) - 1)
                                        : savedStageMatch ? Number(savedStageMatch[1])
                                        : 0
    readonly property bool progressFinished: progressText.indexOf("完成") >= 0 && progressTotal > 0 && completedSteps >= progressTotal && !busy
    readonly property real parsedProgressRatio: {
        if (progressFinished) return 1.0
        if (pointStageMatch && progressTotal > 0) {
            var capturing = progressText.indexOf("采集") >= 0
            var units = Math.max(0, activeStep - (capturing ? 0.5 : 1.0))
            return Math.min(0.95, Math.max(0.04, units / (progressTotal + 1)))
        }
        if (savedStageMatch && progressTotal > 0) {
            return Math.min(0.95, Math.max(0, completedSteps / (progressTotal + 1)))
        }
        return -1
    }
    property real latchedProgressRatio: 0
    onParsedProgressRatioChanged: if (parsedProgressRatio >= 0) latchedProgressRatio = parsedProgressRatio
    onProgressTextChanged: if (progressText === "" || progressText.indexOf("基准位稳定") >= 0) latchedProgressRatio = 0
    readonly property real progressRatio: {
        if (parsedProgressRatio >= 0) return parsedProgressRatio
        if (busy) return Math.max(0.08, latchedProgressRatio)
        return 0
    }
    property string frameMetadata: ""
    property bool hasFrame: false
    property int seenCount: controller.savedImageCount
    property bool historyReady: false
    readonly property bool interactionLocked: busy || teach.jogHeld || teach.choosing
    onBusyChanged: if (busy) expandedPreview = false
    readonly property string meterStage: (controller.metering || {}).stage || ""
    function toggleCrosshair() {
        if (activeCam === 2) showCrosshair2 = !showCrosshair2
        else showCrosshair1 = !showCrosshair1
    }
    function showMetering() { meter.prepare() }
    function takePhoto() { if (ready && page === "main" && !teach.jogHeld) controller.capturePhoto(captureControls.saveOriginal) }
    function syncHistory() {
        var count = controller.savedImageCount
        if (historyReady && count > seenCount) { shutterFlash.restart() }
        else if (count < seenCount) { shutterFlash.stop(); flash.opacity = 0 }
        seenCount = count; historyReady = true
    }
    function openPoseEditor(joints) {
        poseDialog.joints = joints
        pointName.text = ""
        poseEditorOpen = true
        poseDialog.open()
        pointName.forceActiveFocus()
    }
    function confirmPose() {
        if (!poseDialog.telemetryReady || interactionLocked) return
        if (poseDialog.joints) controller.saveJointAngles(pointName.text)
        else controller.saveTcpPose(pointName.text)
    }
    onPageChanged: teach.stopJog()
    Binding {
        target: root.controller; property: "previewVisible"
        value: root.page === "main" && root.visible && root.visibility !== Window.Minimized
    }
    Binding {
        target: root.controller; property: "previewDisplaySize"
        value: Qt.size(Math.max(1, Math.round(cameraImage.width * root.screen.devicePixelRatio)),
                       Math.max(1, Math.round(cameraImage.height * root.screen.devicePixelRatio)))
    }
    function updateFrameMetadataText() {
        const second = root.dualMode && root.controller.activePreviewCamera === 2
        const prefix = root.dualMode ? (second ? "相机 2 · " : "相机 1 · ") : ""
        const model = second ? root.controller.camera2Model : root.controller.cameraModel
        const exposure = second ? root.controller.camera2ActualExposureUs : root.controller.cameraActualExposureUs
        const production = root.controller.undistortionProjection === "square_pixels_v1"
        const projection = production
            ? (root.activeUndistortEnabled ? " · 方形像素" : " · 原图预览")
            : (root.activeUndistortEnabled ? " · 去畸变" : "")
        root.frameMetadata = prefix + model + " · " + root.frameWidth + " × " + root.frameHeight +
                             (root.railsVisible ? "\n" : " · ") + exposure + " μs" + projection
    }
    onRailsVisibleChanged: if (hasFrame) updateFrameMetadataText()
    onControllerChanged: { historyReady = false; seenCount = controller.savedImageCount; shutterFlash.stop(); flash.opacity = 0; historyReady = true; hasFrame = false; frameMetadata = ""; latchedProgressRatio = 0 }
    onClosing: function(event) {
        teach.stopJog()
        if (busy) { event.accepted = false; controller.cancelCollectionOperation() }
        else if (page === "settings" && settings.dirty) { event.accepted = false; settings.requestLeave() }
    }
    Component.onCompleted: { seenCount = controller.savedImageCount; historyReady = true }
    Shortcut { sequence: "Escape"; onActivated: { teach.stopJog(); if (root.busy) root.controller.cancelCollectionOperation(); else root.expandedPreview = false } }
    Shortcut { sequence: "Space"; autoRepeat: false; enabled: root.shortcutReady; onActivated: root.takePhoto() }
    Shortcut { sequence: "S"; autoRepeat: false; enabled: root.shortcutReady; onActivated: root.takePhoto() }
    Shortcut { sequence: "Ctrl+S"; autoRepeat: false; enabled: root.shortcutReady; onActivated: root.takePhoto() }
    Shortcut { sequence: "Tab"; autoRepeat: false; enabled: root.switchShortcutReady; onActivated: root.controller.togglePreviewCamera() }
    Connections {
        target: root.controller
        function onCollectionChanged() {
            root.syncHistory()
            if (root.hasFrame) root.updateFrameMetadataText()
        }
        function onFrameUpdated() {
            if (root.page !== "main") return
            cameraImage.source = "image://camera/current#" + Date.now()
            root.hasFrame = true
            root.updateFrameMetadataText()
        }
        function onFrameCleared() {
            root.hasFrame = false
            root.frameMetadata = ""
        }
        function onCameraOpenedChanged() {
            if (!root.controller.cameraOpened && !root.controller.camera2Opened) {
                root.hasFrame = false
                root.frameMetadata = ""
            }
        }
        function onDualCameraModeChanged() {
            root.hasFrame = false
            root.frameMetadata = ""
        }
        function onActivePreviewCameraChanged() {
            if (root.hasFrame) root.updateFrameMetadataText()
        }
        function onStatusMessageChanged() {
            const prefix = poseDialog.joints ? "关节角已保存" : "TCP 坐标已保存："
            if (poseDialog.visible && root.controller.statusMessage.indexOf(prefix) === 0) poseDialog.close()
        }
        function onRobotConnectedChanged() { if (!root.controller.robotConnected) poseDialog.close() }
    }

    // ==================== MAIN PAGE ====================
    Item {
        anchors.fill: parent; visible: root.page === "main"
        ColumnLayout {
            anchors.fill: parent; spacing: 0
            Rectangle {
                color: Theme.surface; Layout.fillWidth: true; Layout.preferredHeight: root.headerHeight
                Rectangle { anchors.left: parent.left; anchors.right: parent.right; anchors.bottom: parent.bottom; height: 1; color: Theme.hairline }
                RowLayout {
                    anchors.fill: parent; anchors.leftMargin: root.gap + 5; anchors.rightMargin: root.gap + 5; spacing: Math.max(10, root.headFont - 2)
                    CollectIcon { Layout.preferredWidth: Math.max(30, root.headFont * 1.8); Layout.preferredHeight: Layout.preferredWidth }
                    HmiText {
                        text: "COLLECT"; color: Theme.ink; font.pixelSize: root.compact ? 15 : Math.max(19, root.headFont + 6)
                        font.weight: Font.Bold; font.letterSpacing: 1.8
                    }
                    Rectangle { implicitWidth: 1; implicitHeight: 19; color: Theme.hairlineStrong }
                    Rectangle {
                        Layout.fillWidth: true; Layout.minimumWidth: 80; Layout.preferredHeight: 30; radius: 15
                        readonly property color tone: root.controller.motionFault || /失败|异常|故障|意外变化|过慢|超时|不一致|安全限位|未下发|拒绝|无效|无法|未找到/.test(root.controller.statusMessage) ? Theme.danger
                                                    : root.busy ? Theme.accent
                                                    : root.anyCameraOpen ? Theme.ok
                                                    : Theme.warning
                        color: "transparent"
                        RowLayout {
                            anchors.fill: parent; anchors.leftMargin: 10; anchors.rightMargin: 12; spacing: 7
                            Rectangle { width: 7; height: 7; radius: 3.5; color: parent.parent.tone }
                            HmiText {
                                objectName: "globalStatus"; Layout.fillWidth: true
                                text: root.controller.statusMessage; color: parent.parent.tone === Theme.ok ? Theme.ink2 : parent.parent.tone
                                HoverHandler { id: statusHover }
                                ToolTip.visible: statusHover.hovered && truncated; ToolTip.text: text
                                font.pixelSize: root.headFont; elide: Text.ElideRight; wrapMode: Text.NoWrap; verticalAlignment: Text.AlignVCenter
                            }
                        }
                    }
                    // Single / Dual Camera Segmented Trough
                    Rectangle {
                        Layout.preferredHeight: camModeRow.implicitHeight + 6; implicitWidth: camModeRow.implicitWidth + 6
                        radius: 8; color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                        RowLayout {
                            id: camModeRow; anchors.centerIn: parent; spacing: 2
                            CollectButton {
                                objectName: "singleCameraModeButton"; small: true; segmented: true; text: "单相机"
                                implicitHeight: root.headButton - 4; font.pixelSize: root.headFont
                                selected: !root.dualMode
                                enabled: !root.interactionLocked && !root.anyCameraOpen
                                ToolTip.visible: hovered && root.anyCameraOpen; ToolTip.text: "请先断开相机再切换单/双相机模式"
                                onClicked: root.controller.dualCameraMode = false
                            }
                            CollectButton {
                                objectName: "dualCameraModeButton"; small: true; segmented: true; text: "双相机"
                                implicitHeight: root.headButton - 4; font.pixelSize: root.headFont
                                selected: root.dualMode
                                enabled: !root.interactionLocked && !root.anyCameraOpen
                                ToolTip.visible: hovered && root.anyCameraOpen; ToolTip.text: "请先断开相机再切换单/双相机模式"
                                onClicked: root.controller.dualCameraMode = true
                            }
                        }
                    }
                    // Device Connection Status Pills
                    CollectButton {
                        objectName: "openCameraButton"; small: true; quiet: true; statusDot: true
                        implicitHeight: root.headButton; font.pixelSize: root.headFont; leftPadding: root.compact ? 5 : 10
                        danger: root.anyCameraOpen && !root.camerasHealthy
                        dotColor: !root.controller.cameraOpened ? Theme.ink3 : root.controller.camera1Healthy ? Theme.ok : Theme.danger
                        dot2Visible: root.dualMode
                        dot2Color: !root.controller.camera2Opened ? Theme.ink3 : root.controller.camera2Healthy ? Theme.ok : Theme.danger
                        text: root.anyCameraOpen ? "相机已连接" : "连接相机"
                        enabled: !root.interactionLocked
                        ToolTip.visible: hovered; ToolTip.text: root.anyCameraOpen ? "点击断开相机连接" : "点击连接相机并开启预览"
                        onClicked: {
                            if (root.anyCameraOpen) {
                                root.controller.closeCamera()
                            } else {
                                root.controller.openCamera()
                                const linksReady = root.dualMode
                                    ? root.controller.cameraOpened && root.controller.camera2Opened
                                    : root.controller.cameraOpened
                                if (linksReady) root.controller.startPreview()
                            }
                        }
                    }
                    CollectButton {
                        objectName: "connectRobotButton"; small: true; quiet: true; statusDot: true
                        implicitHeight: root.headButton; font.pixelSize: root.headFont; leftPadding: root.compact ? 5 : 10
                        dotColor: root.controller.robotConnected ? Theme.ok : Theme.ink3
                        text: root.controller.robotConnected ? "机器人已连接" : "连接机器人"
                        enabled: !root.interactionLocked
                        ToolTip.visible: hovered; ToolTip.text: root.controller.robotConnected ? "点击断开机器人连接" : "点击连接机器人控制器"
                        onClicked: root.controller.robotConnected ? root.controller.disconnectRobot() : root.controller.connectRobot()
                    }
                    CollectButton {
                        objectName: "settingsButton"; small: true; text: "设置"; quiet: true; glyph: "settings"
                        implicitHeight: root.headButton; font.pixelSize: root.headFont; leftPadding: root.compact ? 5 : 10
                        enabled: !root.interactionLocked
                        onClicked: { settings.reload(); root.page = "settings" }
                    }
                }
            }

            ColumnLayout {
                Layout.fillWidth: true; Layout.fillHeight: true; Layout.margins: root.gap; spacing: root.gap
                RowLayout {
                    id: deck
                    objectName: "mainDeck"
                    Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumHeight: 0
                    spacing: root.gap
                    readonly property int bottomHeight: Math.round(Math.min((root.deckSpace - teach.implicitHeight) * 0.353, 430 * root.uiScale))
                    ColumnLayout {
                        objectName: "captureRail"; visible: !root.expandedPreview
                        Layout.preferredWidth: root.railWidth; Layout.fillWidth: false
                        Layout.fillHeight: true; Layout.minimumHeight: 0; spacing: root.gap
                        CaptureControls {
                            id: captureControls
                            Layout.fillWidth: true; Layout.fillHeight: true
                            Layout.minimumHeight: 0; Layout.minimumWidth: 0
                            root: root; teach: teach
                        }
                        Item {
                            id: cameraSlot; visible: root.railsVisible
                            Layout.fillWidth: true; Layout.preferredHeight: deck.bottomHeight
                        }
                    }
                    Rectangle {
                        id: viewPane
                        objectName: "mainRightColumn"
                        Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumWidth: 0
                        Layout.minimumHeight: 200; color: Theme.surface
                        border.color: Theme.hairline; radius: root.railsVisible ? 4 : Theme.radiusCard
                        Rectangle {
                            objectName: "captureImageArea"; anchors.fill: parent; anchors.margins: 1
                            anchors.topMargin: 1 + cameras.headerHeight
                            anchors.bottomMargin: 1 + cameras.footerHeight
                            color: Theme.viewfinder; clip: true
                            property int seenCount: root.seenCount
                            Image { id: cameraImage; objectName: "cameraImage"; anchors.fill: parent; fillMode: Image.PreserveAspectFit; cache: false; asynchronous: false; visible: root.hasFrame }
                            Rectangle {
                                visible: root.meterStage !== ""
                                anchors.horizontalCenter: parent.horizontalCenter; anchors.bottom: parent.bottom; anchors.bottomMargin: 8
                                width: Math.min(parent.width-8,stageText.implicitWidth+24); height: 32; radius: 6; color: Theme.chip
                                HmiText { id: stageText; anchors.centerIn: parent; width: parent.width-16; horizontalAlignment: Text.AlignHCenter; text: root.meterStage; wrapMode: Text.NoWrap; font.pixelSize: Theme.meta; color: Theme.white; elide: Text.ElideRight }
                            }
                            Item {
                                objectName: "previewCrosshair"; anchors.fill: parent
                                visible: root.hasFrame && root.showCrosshair
                                Rectangle { anchors.verticalCenter: parent.verticalCenter; width: parent.width; height: 1; color: "#28FFFFFF" }
                                Rectangle { anchors.horizontalCenter: parent.horizontalCenter; height: parent.height; width: 1; color: "#28FFFFFF" }
                                Rectangle { anchors.centerIn: parent; width: 120; height: 3; color: Theme.danger; opacity: 0.85 }
                                Rectangle { anchors.centerIn: parent; width: 3; height: 120; color: Theme.danger; opacity: 0.85 }
                            }
                            // Centered Empty State Prompt
                            Column {
                                visible: !root.hasFrame
                                anchors.centerIn: parent; width: Math.max(0, parent.width - 24); spacing: 8
                                CollectIcon { anchors.horizontalCenter: parent.horizontalCenter; width: 32; height: 32; ink: Theme.ink3; opacity: 0.5 }
                                HmiText {
                                    anchors.horizontalCenter: parent.horizontalCenter
                                    width: parent.width; horizontalAlignment: Text.AlignHCenter; wrapMode: Text.Wrap
                                    text: !root.dualMode ? "等待相机画面 · 点击顶部「连接相机」"
                                          : root.activeCam === 2 ? root.controller.camera2StatusMessage
                                          : (root.controller.cameraOpened && root.controller.previewActive && !root.controller.camera1Healthy
                                              ? "相机 1 等待画面或取帧异常，请检查连接"
                                              : "等待相机 1 画面 · 点击顶部「连接相机」")
                                    font.pixelSize: root.headFont; color: Theme.ink3
                                }
                            }
                            // Floating RGB Direction Gizmo
                            DirectionGizmo {
                                objectName: "previewDirectionGizmo"
                                x: (cameraImage.width - cameraImage.paintedWidth) / 2 + 10
                                y: (cameraImage.height + cameraImage.paintedHeight) / 2 - height - 10
                                visible: (!root.dualMode || root.activeCam === 1) && root.hasFrame && root.controller.previewPositiveX !== "none"
                                directionX: root.controller.previewPositiveX; directionY: root.controller.previewPositiveY
                                width: Math.max(0, Math.min(Math.max(96, 112 * root.uiScale), cameraImage.paintedWidth - 16, cameraImage.paintedHeight - 16)); height: width
                            }
                            Rectangle { id: flash; objectName: "shutterFlashOverlay"; anchors.fill: parent; color: Theme.white; opacity: 0 }
                            SequentialAnimation { id: shutterFlash; objectName: "shutterFlashAnimation"; NumberAnimation { target: flash; property: "opacity"; from: 0.5; to: 0; duration: 240 } }
                        }
                        CameraControls {
                            id: cameras; host: root; docked: root.railsVisible
                            parent: docked ? cameraSlot : viewPane
                            anchors.fill: parent
                        }
                    }
                    Item {
                        id: teachRail; objectName: "teachRail"; visible: teach.docked && !root.expandedPreview
                        Layout.preferredWidth: root.railWidth; Layout.fillHeight: true
                    }
                }
                TcpTeachCard {
                    visible: !root.expandedPreview
                    id: teach; Layout.fillWidth: true; Layout.minimumHeight: implicitHeight; Layout.preferredHeight: implicitHeight
                    railHost: root.wideLayout ? teachRail : null
                    uiScale: root.uiScale; railGap: root.gap; railBottomHeight: deck.bottomHeight
                    controller: root.controller; locked: root.busy; tcpReady: root.tcpReady
                    windowReady: root.active && root.visible && root.visibility !== Window.Minimized
                    pageVisible: root.page === "main" && !root.expandedPreview
                    onSavePoseRequested: root.openPoseEditor(false)
                    onSaveJointAnglesRequested: root.openPoseEditor(true)
                }
            }
        }
    }

    MeteringDialog { id: meter; host: root; preview: cameraImage }
    // ==================== SETTINGS PAGE ====================
    SettingsPage { id: settings; objectName: "settingsPage"; anchors.fill: parent; visible: root.page === "settings"; controller: root.controller; locked: root.busy; onLeave: root.page = "main" }

    // ==================== SAVE TCP POSE DIALOG ====================
    Dialog {
        id: poseDialog
        property bool joints: false
        readonly property bool telemetryReady: joints ? teach.jointReady : root.tcpReady
        objectName: "savePoseDialog"
        anchors.centerIn: parent; width: Math.min(480, root.width - 32); modal: true
        title: joints ? "保存机器人关节角" : "保存 TCP 坐标"; closePolicy: Popup.CloseOnEscape
        header: HmiText { objectName: "poseDialogTitle"; text: poseDialog.title; color: Theme.ink; font.pixelSize: Theme.appTitle; font.weight: Font.DemiBold; padding: 18 }
        onClosed: root.poseEditorOpen = false
        background: Rectangle { color: Theme.surface; border.color: Theme.hairlineStrong; radius: Theme.radiusCard }
        contentItem: ColumnLayout {
            spacing: 14
            HmiText { text: poseDialog.joints ? "保存当前 J1–J6（°）" : "当前工具：" + root.controller.selectedTcp; Layout.fillWidth: true; color: Theme.ink }
            HmiText { text: "点位名称 · 留空使用时间戳"; Layout.fillWidth: true; font.pixelSize: Theme.meta }
            CollectField { id: pointName; objectName: "pointNameInput"; mono: false; Layout.fillWidth: true; enabled: poseDialog.telemetryReady && !root.interactionLocked; onAccepted: root.confirmPose(); Keys.onEscapePressed: { poseDialog.close(); event.accepted = true } }
            HmiText { Layout.fillWidth: true; text: root.controller.statusMessage; font.pixelSize: Theme.meta }
            RowLayout { Item { Layout.fillWidth: true } CollectButton { text: "返回"; quiet: true; onClicked: poseDialog.close() } CollectButton { objectName: "confirmPoseButton"; text: "保存点位"; primary: true; enabled: poseDialog.telemetryReady && !root.interactionLocked; onClicked: root.confirmPose() } }
        }
    }
}
