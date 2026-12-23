import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."
CollectCard {
    id: card
    objectName: "tcpTeachCard"
    property var controller
    property Item railHost
    property real uiScale: 1
    property int railGap: 14
    property int railBottomHeight: 430
    property Item currentRail
    readonly property bool docked: !!currentRail
    function px(n) { return Math.round(n * uiScale) }
    readonly property int bodySize: docked ? Math.max(13, px(20)) : Theme.meta
    readonly property int titleSize: docked ? Math.max(15, px(24)) : Theme.body
    readonly property int smallSize: docked ? Math.max(11, px(17)) : Theme.micro
    readonly property int controlHeight: docked ? Math.max(28, px(56)) : 30
    readonly property int jogHeight: docked ? Math.max(32, px(62)) : compact ? 29 : 34
    readonly property int axisSpacing: docked ? px(13) : compact ? 4 : 8
    readonly property int labelWidth: docked ? Math.max(23, px(42)) : 0
    readonly property int labelGap: docked ? px(9) : 3
    property bool locked: false
    property bool windowReady: false
    property bool pageVisible: true
    property bool tcpReady: false
    signal savePoseRequested()
    signal saveJointAnglesRequested()
    property var jointTargetValues: []
    property string importedKind: ""
    property string pendingCoordinates: ""
    readonly property bool flange: importedKind === "flange"
    readonly property bool cameraTcp: controller.cameraTcpSelected
    readonly property bool targetReady: flange ? controller.robotConnected : poseReady && !cameraTcp
    readonly property bool choosing: typeDialog.visible
    readonly property bool compact: width < 940
    readonly property int actionsWidth: docked ? Math.max(124, px(224)) : compact ? 162 : width < 1120 ? 194 : 232
    readonly property int headingWidth: docked ? Math.max(48, px(94)) : compact ? 40 : 52
    readonly property bool jointTargetPending: jointTargetValues.length === 6
    readonly property bool jointReady: controller.robotConnected && controller.jointAnglesReady
                                       && controller.jointAngleValues.length === 6
    readonly property bool canMoveJoints: jointReady && jointTargetPending && !locked && !jogHeld && pageVisible && windowReady
    property bool targetDraft: false
    property var draftTexts: []
    readonly property var axisNames: ["X", "Y", "Z", "Rx", "Ry", "Rz"]
    property int editedAxis: -1
    property string feedback: ""
    property string lastSelectedTcp: ""
    property int heldAxis: -1
    property int heldSign: 0
    property var lease: 0
    readonly property bool jogHeld: heldAxis >= 0
    readonly property bool narrow: width < 930
    readonly property bool wide: width >= 1220
    readonly property bool tcpSelectorActive: tcpSelector.activeFocus || tcpSelector.popup.visible
    readonly property bool poseReady: controller.robotConnected && controller.selectedTcp !== "" && controller.tcpPoseValid && controller.tcpPoseFresh && controller.tcpPoseTool === controller.selectedTcp && actualValues.length === 6 && actualValues.every(function(v) { return isFinite(Number(v)) })
    readonly property var actualValues: controller.tcpDisplayPoseValues
    readonly property string targetText: draftTexts.join(",")
    readonly property var parsed: controller.parseTcpTarget(targetText)
    readonly property bool speedsValid: linearSpeed.acceptableInput && angularSpeed.acceptableInput && Number(linearSpeed.text) > 0 && Number(angularSpeed.text) > 0
    readonly property bool canJog: !cameraTcp && poseReady && !targetDraft && !jointTargetPending && !choosing && !locked && !jogHeld && speedsValid && windowReady && pageVisible
    readonly property string reason: controller.motionFault ? "停止尚未确认，请重试停止" : locked ? controller.manualMoveProgress || "操作进行中" : !controller.robotConnected ? "连接机器人后可示教" : !controller.selectedTcp ? "请选择 TCP 工具" : !poseReady ? controller.tcpPoseStatus || "位姿已过期，等待新数据" : cameraTcp ? "相机光心坐标只读" : !speedsValid ? "请填写有效的手动速度" : targetDraft ? parsed.valid ? "目标待执行 · 长按微调已暂停" : "请输入六个有效目标数值" : "长按 ± 250 ms 开始微调，松开停止 · BASE"
    readonly property int baseHeight: docked ? Math.max(110, px(176)) : compact ? 150 : 174
    padding: docked ? px(15) : compact ? 8 : 12
    horizontalPadding: docked ? px(20) : padding
    implicitWidth: 480
    implicitHeight: baseHeight + (targetDraft || jointTargetPending || feedback ? (docked ? Math.max(30, px(48)) : 25) : 0)
    function format(value) { return Number(value).toFixed(2) }
    function beginEdit(axis, value) {
        if (cameraTcp || importedKind || jointTargetPending) return
        var next = targetDraft ? draftTexts.slice() : actualValues.map(function(v) { return Number(v).toString() })
        while (next.length < 6) next.push("")
        next[axis] = value
        draftTexts = next; editedAxis = axis; targetDraft = true; feedback = ""
    }
    function clearTarget() {
        targetDraft = false; editedAxis = -1; draftTexts = []; importedKind = ""; jointTargetValues = []
        feedback = ""; pendingCoordinates = ""
    }
    function useCurrent() {
        if (locked || jogHeld) return
        clearTarget()
        card.forceActiveFocus()
    }
    function loadPose(coordinates, kind, tool) {
        var converted = controller.convertTcpPose(coordinates, "axis", controller.orientationMode)
        if (!converted.valid) { feedback = converted.error; return }
        importedKind = kind
        draftTexts = converted.values.map(function(v) { return Number(v).toString() })
        targetDraft = true
        feedback = kind === "flange" ? "已识别法兰位姿 · 不使用工具偏移" : "已导入 TCP · " + tool
    }
    function changeMode(mode) {
        if (locked || jogHeld || mode === controller.orientationMode) return
        if (targetDraft) {
            var result = controller.convertTcpPose(targetText, controller.orientationMode, mode)
            if (!result.valid) { feedback = result.error; return }
            draftTexts = result.values.map(function(v) { return Number(v).toString() })
        }
        controller.orientationMode = mode
        if (!importedKind) feedback = ""
    }
    function applyLinearPreset(speed) {
        if (locked || jogHeld) return
        linearSpeed.text = String(speed)
        if (card.speedsValid) controller.setManualSpeeds(Number(speed), Number(angularSpeed.text))
    }
    function pressJog(axis, sign) {
        if (!canJog) return
        controller.setManualSpeeds(Number(linearSpeed.text), Number(angularSpeed.text))
        heldAxis = axis; heldSign = sign; holdDelay.restart()
    }
    function stopJog() {
        holdDelay.stop()
        var token = lease
        lease = 0; heldAxis = -1; heldSign = 0
        if (token > 0) controller.stopTcpJog(token)
    }
    function moveTarget() {
        if (locked || jogHeld || !targetDraft || !parsed.valid || !targetReady || !speedsValid || !windowReady || !pageVisible) return
        controller.setManualSpeeds(Number(linearSpeed.text), Number(angularSpeed.text))
        if (importedKind) controller.moveImportedPose(importedKind)
        else controller.moveTcpToDisplay(targetText, controller.orientationMode)
        if (controller.manualMoveActive) clearTarget()
    }
    function moveJointTarget() {
        if (!canMoveJoints) return
        controller.moveToJointAngles(jointTargetValues.join(","))
        if (controller.manualMoveActive) clearTarget()
    }
    onWindowReadyChanged: if (!windowReady) stopJog()
    onPageVisibleChanged: if (!pageVisible) stopJog()
    onWidthChanged: if (jogHeld) stopJog()
    onYChanged: if (jogHeld) stopJog()
    onRailHostChanged: {
        // Read focus before changing any parent. Qt can clear it during reparenting.
        const editor = [linearSpeed, angularSpeed, tcpSelector, orientation].find(function(field) {
            return field && field.activeFocus
        })
        currentRail = railHost
        if (editor && pageVisible && windowReady && editor.enabled) editor.forceActiveFocus()
    }
    Component.onCompleted: lastSelectedTcp = controller.selectedTcp
    Component.onDestruction: stopJog()
    Timer {
        id: holdDelay; interval: 250
        onTriggered: {
            if (!card.jogHeld || !card.windowReady || !card.pageVisible || !card.poseReady || card.targetDraft || card.locked) { card.stopJog(); return }
            card.lease = card.controller.beginTcpJog(card.heldAxis, card.heldSign, card.controller.orientationMode)
            if (card.lease <= 0) card.stopJog()
        }
    }
    Timer {
        interval: 100; running: card.jogHeld; repeat: true
        onTriggered: {
            if (!card.windowReady || !card.pageVisible || !card.poseReady) { card.stopJog(); return }
            if (card.lease > 0) card.controller.renewTcpJog(card.lease)
        }
    }
    Connections {
        target: card.controller
        function onCoordinatesImported(coordinates, kind, tcpName, error) {
            card.clearTarget()
            if (error) { card.feedback = error; return }
            if (kind === "joint") {
                var parsed = card.controller.parseTcpTarget(coordinates)
                if (parsed.valid) card.jointTargetValues = parsed.values
                else card.feedback = parsed.error
            } else if (kind === "unmarked") {
                card.pendingCoordinates = coordinates
                typeDialog.open()
            } else if (kind === "flange" || kind === "tcp") {
                card.loadPose(coordinates, kind, tcpName)
            }
        }
        function onTcpToolsChanged() {
            if (card.lastSelectedTcp !== card.controller.selectedTcp) {
                card.stopJog()
                if (!card.jointTargetPending) card.clearTarget()
                typeDialog.close()
                card.lastSelectedTcp = card.controller.selectedTcp
            }
        }
        function onRobotConnectedChanged() {
            if (!card.controller.robotConnected) { card.stopJog(); card.clearTarget(); typeDialog.close() }
        }
    }
    Dialog {
        id: typeDialog; objectName: "coordinateTypeDialog"
        parent: Overlay.overlay; anchors.centerIn: parent; width: Math.min(500, parent.width - 32)
        modal: true; padding: 20; closePolicy: Popup.CloseOnEscape
        background: Rectangle { color: Theme.surface; border.color: Theme.hairlineStrong; radius: 10 }
        contentItem: ColumnLayout {
            spacing: 14
            HmiText { text: "确认坐标类型"; color: Theme.ink; font.pixelSize: Theme.appTitle }
            HmiText { Layout.fillWidth: true; text: "文件只有六项坐标，无法确认工具。请选择基坐标系下的位姿类型。角度将按轴角（°）读取。" }
            HmiText { Layout.fillWidth: true; text: card.pendingCoordinates; font.family: Theme.mono; wrapMode: Text.WrapAnywhere }
            RowLayout {
                CollectButton { text: "取消"; onClicked: typeDialog.reject() }
                Item { Layout.fillWidth: true }
                CollectButton {
                    text: "法兰位姿"; objectName: "chooseFlange"
                    onClicked: { card.loadPose(card.pendingCoordinates, "flange", ""); typeDialog.accept() }
                }
                CollectButton {
                    text: "当前 TCP"; objectName: "chooseCurrentTcp"; enabled: card.poseReady && !card.cameraTcp
                    onClicked: { card.loadPose(card.pendingCoordinates, "tcp", card.controller.selectedTcp); typeDialog.accept() }
                }
            }
        }
    }
    // The controls have a single lifetime. Resizing only changes their visual
    // parent, so drafts, speed edits and the selected tool survive a reflow.
    ColumnLayout {
        parent: card.currentRail || card.contentItem
        anchors.fill: parent; spacing: card.railGap; visible: card.docked
        CollectCard {
            id: teachRail; objectName: "teachSettings"
            implicitHeight: 0; implicitWidth: 0
            Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumHeight: 0
            padding: Math.min(card.px(24), Math.round(card.railBottomHeight * 0.06))
        }
        CollectCard {
            id: files; objectName: "coordinateActions"
            implicitHeight: card.railBottomHeight; implicitWidth: 0
            Layout.fillWidth: true
            padding: Math.round(card.railBottomHeight * 0.055)
            ColumnLayout {
                anchors.fill: parent; spacing: Math.round(card.railBottomHeight * 0.03)
                RowLayout {
                    spacing: card.px(12)
                    CollectIcon { glyph: "folder"; implicitWidth: card.px(28); implicitHeight: implicitWidth }
                    HmiText { text: "坐标操作"; color: Theme.ink; font.pixelSize: card.titleSize; font.weight: Font.DemiBold }
                }
                Item { Layout.fillHeight: true }
                Item { id: railCopy; Layout.fillWidth: true; Layout.preferredHeight: Math.round(card.railBottomHeight * 0.145) }
                Item { id: railSavePose; Layout.fillWidth: true; Layout.preferredHeight: railCopy.Layout.preferredHeight }
                Item { id: railSaveJoints; Layout.fillWidth: true; Layout.preferredHeight: railCopy.Layout.preferredHeight }
                Item { Layout.fillWidth: true; Layout.fillHeight: true
                    Rectangle { anchors.verticalCenter: parent.verticalCenter; width: parent.width; height: 1; color: Theme.hairline }
                }
                Item { id: railImport; Layout.fillWidth: true; Layout.preferredHeight: railCopy.Layout.preferredHeight }
            }
        }
    }
    GridLayout {
        id: controls; objectName: "teachSpeedRow"
        parent: card.docked ? teachRail.contentItem : inlineControls
        anchors.fill: parent
        columns: card.docked ? 1 : 12
        rowSpacing: card.docked ? Math.min(card.px(20), Math.floor(card.railBottomHeight / 24)) : 0
        columnSpacing: card.narrow ? 4 : 6
        RowLayout {
            visible: !card.compact; spacing: card.px(12)
            Layout.fillWidth: card.docked
            CollectIcon { visible: card.docked; glyph: "move"; implicitWidth: card.px(28); implicitHeight: implicitWidth }
            HmiText { text: "机器人示教"; color: Theme.ink; font.weight: Font.DemiBold; font.pixelSize: card.docked ? card.titleSize : 15; Layout.rightMargin: 8 }
            Item { visible: card.docked; Layout.fillWidth: true }
            HmiText { visible: card.docked; text: "BASE"; font.family: Theme.mono; font.pixelSize: card.smallSize }
        }
        HmiText { visible: card.docked; text: "TCP 工具"; font.pixelSize: card.bodySize }
        RowLayout {
            Layout.fillWidth: card.docked; spacing: card.docked ? card.railGap : 4
            TcpSelector {
                id: tcpSelector; objectName: "tcpSelector"; controller: card.controller
                Layout.fillWidth: card.docked; Layout.minimumWidth: 0
                Layout.preferredWidth: card.narrow ? 110 : 154; implicitHeight: card.controlHeight
                font.family: card.docked ? Theme.mono : Theme.sans
                font.pixelSize: card.docked ? Math.max(14, card.px(23)) : Theme.meta
                enabled: !card.locked && !card.jogHeld && card.controller.robotConnected && card.controller.tcpNames.length > 0
            }
            CollectButton {
                objectName: "refreshTcpButton"; text: "↻"; font.pixelSize: card.docked ? Math.max(19,card.px(30)) : 18
                small: true; quiet: !card.docked; leftPadding: 0
                implicitHeight: card.controlHeight; implicitWidth: card.controlHeight
                enabled: !card.locked && !card.jogHeld && card.controller.robotConnected
                ToolTip.visible: hovered; ToolTip.text: "刷新 TCP 工具列表"
                onClicked: card.controller.refreshTcpTools()
            }
        }
        Item { visible: !card.docked; Layout.fillWidth: true }
        RowLayout {
            Layout.fillWidth: card.docked
            HmiText { visible: card.docked; Layout.fillWidth: true; text: "姿态表示"; font.pixelSize: card.bodySize; color: Theme.ink }
            CompactSelector {
                id: orientation; objectName: "orientationModeSelector"
                implicitWidth: card.docked ? Math.max(144,card.px(254)) : 112; implicitHeight: card.controlHeight
                model: ["轴角", "欧拉角 ZYX"]; currentIndex: card.controller.orientationMode === "euler" ? 1 : 0
                enabled: !card.locked && !card.jogHeld && (!card.targetDraft || card.parsed.valid)
                onActivated: {
                    card.changeMode(currentIndex === 1 ? "euler" : "axis")
                    // Rebind even when a rejected conversion emitted no NOTIFY.
                    currentIndex = Qt.binding(function() { return card.controller.orientationMode === "euler" ? 1 : 0 })
                }
                Rectangle {
                    visible: card.docked; anchors.fill: parent; anchors.margins: 1
                    color: Theme.surfaceAlt; radius: Theme.radiusControl; z: 1
                    RowLayout {
                        anchors.fill: parent; anchors.margins: 2; spacing: 2
                        Repeater {
                            model: orientation.model
                            CollectButton {
                                objectName: index === 0 ? "axisModeButton" : "eulerModeButton"
                                Layout.fillWidth: true; Layout.fillHeight: true
                                text: modelData; leftPadding: 4; font.pixelSize: card.bodySize
                                segmented: true; selected: orientation.currentIndex === index
                                onClicked: card.changeMode(index === 1 ? "euler" : "axis")
                            }
                        }
                    }
                }
            }
        }
        Rectangle { visible: card.docked; Layout.fillWidth: true; implicitHeight: 1; color: Theme.hairline }
        RowLayout {
            Layout.fillWidth: card.docked; spacing: card.narrow ? 4 : 6
            HmiText { Layout.fillWidth: card.docked; text: card.docked ? "平移速度" : "平移"; font.pixelSize: card.bodySize }
            CollectField {
                id: linearSpeed; objectName: "manualLinearSpeedInput"
                implicitWidth: card.docked ? card.px(190) : 56; implicitHeight: card.controlHeight
                font.pixelSize: card.docked ? Math.max(14, card.px(25)) : Theme.meta
                leftPadding: card.docked ? card.px(12) : 4; rightPadding: card.docked ? card.px(66) : 4
                horizontalAlignment: card.docked ? TextInput.AlignLeft : TextInput.AlignHCenter
                text: String(card.controller.manualLinearSpeedMmS); enabled: !card.locked && !card.jogHeld
                validator: DoubleValidator { bottom: 1; top: 1000; decimals: 2; locale: "C" }
                invalid: !acceptableInput
                onEditingFinished: if (card.speedsValid) card.controller.setManualSpeeds(Number(text), Number(angularSpeed.text))
                HmiText { visible: card.docked; anchors.verticalCenter: parent.verticalCenter; anchors.right: parent.right; anchors.rightMargin: card.px(12); text: "mm/s"; font.pixelSize: card.smallSize }
            }
            HmiText { visible: !card.docked; text: "mm/s"; font.pixelSize: Theme.micro; color: Theme.ink3 }
        }
        RowLayout {
            visible: card.docked || card.wide; Layout.fillWidth: card.docked; spacing: card.docked ? card.px(12) : 2
            Repeater {
                model: [{label: "慢", spd: 2}, {label: "中", spd: 10}, {label: "快", spd: 50}]
                CollectButton {
                    text: modelData.label + (card.docked ? "  " + modelData.spd : "")
                    Layout.fillWidth: card.docked; implicitHeight: card.docked ? card.controlHeight : 24
                    font.pixelSize: card.docked ? card.bodySize : Theme.micro; leftPadding: 6
                    selected: Number(linearSpeed.text) === modelData.spd
                    enabled: !card.locked && !card.jogHeld
                    onClicked: card.applyLinearPreset(modelData.spd)
                    ToolTip.visible: hovered; ToolTip.text: "设为 " + modelData.spd + " mm/s"
                }
            }
        }
        RowLayout {
            Layout.fillWidth: card.docked; spacing: card.narrow ? 4 : 6
            HmiText { visible: card.width >= 740; Layout.fillWidth: card.docked; text: card.docked ? "旋转速度" : "旋转"; font.pixelSize: card.bodySize }
            CollectField {
                id: angularSpeed; objectName: "manualAngularSpeedInput"
                implicitWidth: card.docked ? card.px(190) : 50; implicitHeight: card.controlHeight
                font.pixelSize: card.docked ? Math.max(14, card.px(25)) : Theme.meta
                leftPadding: card.docked ? card.px(12) : 4; rightPadding: card.docked ? card.px(46) : 4
                horizontalAlignment: card.docked ? TextInput.AlignLeft : TextInput.AlignHCenter
                text: String(card.controller.manualAngularSpeedDegS); enabled: !card.locked && !card.jogHeld
                validator: DoubleValidator { bottom: 0.1; top: 180; decimals: 2; locale: "C" }
                invalid: !acceptableInput
                ToolTip.visible: hovered; ToolTip.text: "用于长按旋转微调；移动到输入坐标时使用平移速度，由机器人规划姿态变化"
                onEditingFinished: if (card.speedsValid) card.controller.setManualSpeeds(Number(linearSpeed.text), Number(text))
                HmiText { visible: card.docked; anchors.verticalCenter: parent.verticalCenter; anchors.right: parent.right; anchors.rightMargin: card.px(12); text: "°/s"; font.pixelSize: card.smallSize }
            }
            HmiText { visible: !card.docked; text: "°/s"; font.pixelSize: Theme.micro; color: Theme.ink3 }
        }
        Item { visible: card.docked; Layout.fillHeight: true }
        Rectangle {
            visible: card.docked && card.railBottomHeight >= card.px(335)
            Layout.fillWidth: true; implicitHeight: card.controlHeight; color: Theme.surfaceAlt; radius: Theme.radiusControl
            Row {
                anchors.verticalCenter: parent.verticalCenter; x: card.px(15); spacing: card.px(10)
                CollectIcon { glyph: "move"; width: card.px(22); height: width; anchors.verticalCenter: parent.verticalCenter }
                HmiText { text: card.cameraTcp ? "光心坐标 · 仅供查看和保存" : "长按 ± 微调，松开停止"; font.pixelSize: card.smallSize }
            }
        }
    }
    Item {
        id: railStop; visible: card.docked
        anchors.right: parent.right; anchors.top: parent.top; anchors.bottom: parent.bottom
        width: Math.max(64, card.px(120))
    }
    ColumnLayout {
        anchors.fill: parent; anchors.rightMargin: card.docked ? railStop.width + card.px(23) : 0
        spacing: card.docked ? card.px(11) : card.compact ? 4 : 7
        RowLayout {
            visible: !card.docked; Layout.fillWidth: true; Layout.preferredHeight: 30; spacing: card.narrow ? 4 : 6
            Item { id: inlineControls; Layout.fillWidth: true; implicitHeight: 30 }
            Item {
                id: inlineImport; implicitWidth: importButton.implicitWidth; implicitHeight: 30
                CollectButton {
                    id: importButton; objectName: "importCoordinatesButton"; text: "导入坐标"; small: !card.docked; glyph: "import"
                    parent: card.docked ? railImport : inlineImport; anchors.fill: parent; font.pixelSize: card.bodySize
                    selected: card.docked
                    enabled: !card.locked && !card.jogHeld && !card.controller.coordinatesImporting
                    onClicked: card.controller.chooseCoordinateFile()
                }
            }
            Item {
                id: inlineStop; implicitWidth: stopButton.implicitWidth; implicitHeight: 30
                CollectButton {
                    id: stopButton; objectName: "teachStopButton"; parent: card.docked ? railStop : inlineStop; anchors.fill: parent
                    text: card.controller.motionFault ? "重试停止" : "停止"; small: true
                    font.pixelSize: card.docked ? (card.controller.motionFault ? card.bodySize : card.titleSize) : Theme.meta
                    glyph: card.docked ? "" : "stop"; danger: true; solidDanger: card.locked || card.jogHeld || card.controller.motionFault
                    topPadding: card.docked ? card.px(42) : 0
                    enabled: card.locked || card.jogHeld
                    onClicked: { card.stopJog(); card.controller.cancelCollectionOperation() }
                    CollectIcon {
                        visible: card.docked; glyph: "stop"; ink: stopButton.solidDanger ? Theme.white : Theme.danger
                        width: card.px(36); height: width; anchors.centerIn: parent; anchors.verticalCenterOffset: -card.px(20)
                    }
                }
            }
        }
        Rectangle { visible: !card.docked; Layout.fillWidth: true; implicitHeight: 1; color: Theme.hairline }
        RowLayout {
            objectName: "teachAxes"; Layout.fillWidth: true; Layout.fillHeight: true; spacing: card.axisSpacing
            Column {
                Layout.preferredWidth: card.headingWidth
                HmiText { text: card.flange ? "法兰" : card.cameraTcp ? "光心" : "TCP"; font.pixelSize: card.titleSize; color: card.targetDraft ? Theme.warningText : Theme.ink; font.weight: Font.DemiBold }
                HmiText { text: card.targetDraft ? "目标" : "BASE"; font.pixelSize: card.smallSize }
            }
            Repeater {
                model: card.axisNames
                GridLayout {
                    id: axisCard; property int axis: index
                    readonly property int buttonWidth: card.docked
                        ? Math.max(20, Math.min(card.jogHeight, Math.floor((width - card.labelWidth - card.labelGap - Math.max(64, card.px(138))) / 2)))
                        : Math.max(16, Math.min(34, Math.floor((width - 50) / 2)))
                    Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0
                    columns: card.docked ? 2 : 1; rowSpacing: 3; columnSpacing: card.labelGap
                    GridLayout {
                        Layout.alignment: Qt.AlignHCenter; Layout.preferredWidth: card.docked ? card.labelWidth : -1
                        columns: card.docked ? 1 : 2; columnSpacing: 5; rowSpacing: 0
                        HmiText {
                            Layout.alignment: Qt.AlignHCenter; text: modelData; font.family: Theme.mono
                            font.pixelSize: card.docked ? card.px(25) : 12; font.bold: card.docked
                            color: !card.docked ? Theme.ink : index < 3 ? "#8CBEFF" : "#83DFCE"
                        }
                        HmiText { Layout.alignment: Qt.AlignHCenter; text: index < 3 ? "mm" : "°"; font.pixelSize: card.smallSize; color: Theme.ink3 }
                    }
                    Item {
                        Layout.fillWidth: true; Layout.minimumWidth: 0; Layout.preferredWidth: 1; Layout.preferredHeight: card.jogHeight
                        CollectField {
                            objectName: "tcpAxis" + axisCard.axis
                            anchors.fill: parent; anchors.leftMargin: axisCard.buttonWidth - 1; anchors.rightMargin: anchors.leftMargin
                            text: card.importedKind ? card.format(card.draftTexts[axisCard.axis])
                                  : card.targetDraft ? (card.draftTexts[axisCard.axis] || "") : card.poseReady ? card.format(card.actualValues[axisCard.axis]) : "—"
                            // Keep the sign visible when a long value loses focus.
                            clip: true
                            onActiveFocusChanged: if (!activeFocus) cursorPosition = 0
                            horizontalAlignment: contentWidth > width - 2 ? TextInput.AlignLeft : TextInput.AlignHCenter
                            font.family: Theme.mono; font.bold: card.docked
                            font.pixelSize: card.docked ? Math.max(12, Math.min(card.px(30), Math.floor(width / 4.7))) : width < 62 ? 11 : width < 75 ? 13 : 14
                            padding: 1; leftPadding: 1; rightPadding: 1
                            enabled: !card.locked && !card.jogHeld && (card.poseReady || card.targetDraft)
                            readOnly: card.cameraTcp || !!card.importedKind || card.jointTargetPending
                            draft: card.targetDraft
                            invalid: card.targetDraft && (text.trim() === "" || !isFinite(Number(text)))
                            onTextEdited: card.beginEdit(axisCard.axis, text)
                            Keys.onReturnPressed: event.accepted = true
                            Keys.onEnterPressed: event.accepted = true
                            Keys.onSpacePressed: event.accepted = true
                            ToolTip.visible: hovered
                            ToolTip.text: card.targetDraft ? "目标 · " + card.draftTexts[axisCard.axis] : card.cameraTcp ? "当前相机光心 · BASE 坐标" : "当前坐标 · 编辑后冻结六个目标值"
                        }
                        Repeater {
                            model: [-1, 1]
                            Rectangle {
                                id: jog; property int sign: modelData
                                x: sign < 0 ? 0 : parent.width - width; width: axisCard.buttonWidth; height: parent.height
                                objectName: "jog" + axisCard.axis + (sign < 0 ? "Minus" : "Plus")
                                property bool ownHold: card.heldAxis === axisCard.axis && card.heldSign === sign
                                property bool joggingNow: ownHold && card.lease > 0
                                enabled: card.canJog || ownHold
                                opacity: enabled ? 1 : 0.38; radius: Theme.radiusControl; clip: true
                                color: joggingNow ? Theme.accentSoft : jogArea.containsMouse ? Theme.hairlineStrong : card.docked ? "#28364A" : Theme.raised
                                border.width: 1
                                border.color: ownHold ? Theme.accent : jogArea.containsMouse || card.docked ? Theme.hairlineStrong : Theme.hairline
                                // 250ms press-and-hold charge fill feedback
                                Rectangle {
                                    id: chargeFill
                                    anchors.left: parent.left; anchors.top: parent.top; anchors.bottom: parent.bottom
                                    width: jog.joggingNow ? parent.width : 0
                                    color: Theme.accentSoft
                                    visible: jog.ownHold
                                    PropertyAnimation {
                                        id: chargeAnim
                                        target: chargeFill; property: "width"
                                        from: 0; to: jog.width; duration: 250
                                    }
                                }
                                onOwnHoldChanged: {
                                    if (ownHold) chargeAnim.restart()
                                    else { chargeAnim.stop(); chargeFill.width = 0 }
                                }
                                HmiText { anchors.centerIn: parent; text: sign < 0 ? "−" : "+"; font.pixelSize: card.docked ? card.px(37) : 18; color: jog.ownHold ? Theme.white : Theme.ink }
                                MouseArea {
                                    id: jogArea; objectName: "jogSurface" + axisCard.axis + (sign < 0 ? "Minus" : "Plus"); anchors.fill: parent; hoverEnabled: true; acceptedButtons: Qt.LeftButton
                                    onPressed: card.pressJog(axisCard.axis, sign)
                                    onReleased: if (jog.ownHold) card.stopJog()
                                    onCanceled: if (jog.ownHold) card.stopJog()
                                    onExited: if (jog.ownHold) card.stopJog()
                                }
                                ToolTip.visible: jogArea.containsMouse; ToolTip.text: card.canJog ? "长按 250ms 微调，松开立即停止" : card.reason
                            }
                        }
                    }
                }
            }
            RowLayout {
                Layout.minimumWidth: card.actionsWidth; Layout.maximumWidth: card.actionsWidth; Layout.alignment: card.docked ? Qt.AlignVCenter : Qt.AlignBottom; spacing: 4
                Item {
                    id: inlineCopy; visible: !card.docked; implicitWidth: copyPose.implicitWidth; implicitHeight: 32
                    CollectButton {
                        id: copyPose; parent: card.docked ? railCopy : inlineCopy; anchors.fill: parent
                        objectName: "copyPoseButton"; small: !card.docked; glyph: "copy"; leftPadding: 6
                        text: card.docked ? "复制当前 TCP 坐标" : ""; font.pixelSize: card.bodySize
                        enabled: card.poseReady
                        ToolTip.visible: hovered; ToolTip.text: "复制当前 TCP 坐标"
                        onClicked: card.controller.copyCurrentTcpCoordinates(card.controller.orientationMode)
                    }
                }
                Item {
                    id: inlineSavePose; visible: !card.docked; implicitWidth: savePose.implicitWidth; implicitHeight: 32
                    CollectButton {
                        id: savePose; parent: card.docked ? railSavePose : inlineSavePose; anchors.fill: parent
                        objectName: "savePoseButton"; glyph: "save"; small: !card.docked; leftPadding: 6
                        text: card.docked ? "保存当前 TCP 坐标" : card.width >= 1120 ? "保存" : ""; font.pixelSize: card.bodySize
                        enabled: !card.locked && !card.jogHeld && card.tcpReady && !card.flange && (!card.cameraTcp || card.poseReady)
                        ToolTip.visible: hovered; ToolTip.text: "保存当前 TCP"
                        onClicked: card.savePoseRequested()
                    }
                }
                CollectButton {
                    objectName: "manualMoveButton"; small: true; primary: enabled
                    text: card.flange ? "移动到目标法兰" : card.cameraTcp ? "相机坐标只读" : card.importedKind ? "移动到目标 TCP" : "移动到坐标"
                    Layout.fillWidth: true; leftPadding: 3; font.pixelSize: card.compact ? 11 : card.bodySize
                    implicitHeight: card.docked ? card.jogHeight : 32
                    enabled: !card.locked && !card.jogHeld && card.targetDraft && card.parsed.valid && card.targetReady && card.speedsValid
                    focusPolicy: Qt.NoFocus
                    Keys.onReturnPressed: event.accepted = true
                    Keys.onEnterPressed: event.accepted = true
                    Keys.onSpacePressed: event.accepted = true
                    onClicked: card.moveTarget()
                }
            }
        }
        Rectangle { Layout.fillWidth: true; implicitHeight: 1; color: Theme.hairline }
        RowLayout {
            objectName: "jointAxes"; Layout.fillWidth: true; spacing: card.axisSpacing
            HmiText { text: "关节角"; Layout.preferredWidth: card.headingWidth; color: Theme.ink; font.pixelSize: card.docked ? card.titleSize : 13; font.weight: Font.DemiBold }
            Repeater {
                model: 6
                Item {
                    Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0
                    implicitHeight: Math.max(card.docked ? card.controlHeight : 0, jointValues.implicitHeight)
                    Rectangle {
                        visible: card.docked; x: card.labelWidth + card.labelGap
                        width: parent.width - x; height: parent.height; radius: Theme.radiusControl; color: "#1D2530"
                    }
                    HmiText {
                        visible: card.docked; width: card.labelWidth; anchors.verticalCenter: parent.verticalCenter
                        text: "J" + (index + 1); font.family: Theme.mono; font.pixelSize: card.px(22); font.bold: true
                        horizontalAlignment: Text.AlignHCenter
                    }
                    Column {
                        id: jointValues
                        anchors.centerIn: parent; anchors.horizontalCenterOffset: card.docked ? (card.labelWidth + card.labelGap) / 2 : 0
                        Row {
                            anchors.horizontalCenter: parent.horizontalCenter; spacing: card.docked || card.compact ? 2 : 5
                            HmiText { visible: !card.docked; text: "J" + (index + 1); font.family: Theme.mono; font.pixelSize: Theme.micro }
                            HmiText {
                                objectName: "jointAxis" + index; font.family: Theme.mono
                                font.pixelSize: card.docked ? card.px(card.jointTargetPending ? 20 : 26) : card.compact ? 11 : 13
                                color: card.jointReady ? Theme.ink : Theme.ink3
                                text: card.jointReady ? card.format(card.controller.jointAngleValues[index]) : "—"
                            }
                            HmiText { text: "°"; font.pixelSize: card.docked ? card.px(22) : 11 }
                        }
                        HmiText {
                            objectName: "jointTargetAxis" + index; visible: card.jointTargetPending
                            anchors.horizontalCenter: parent.horizontalCenter
                            text: card.jointTargetPending ? "目标 " + card.format(card.jointTargetValues[index]) : ""
                            font.pixelSize: card.smallSize; color: Theme.warningText
                        }
                    }
                }
            }
            RowLayout {
                Layout.minimumWidth: card.actionsWidth; Layout.maximumWidth: card.actionsWidth; spacing: 4
                Item { visible: !card.docked; Layout.preferredWidth: copyPose.implicitWidth }
                Item {
                    id: inlineSaveJoints; visible: !card.docked; implicitWidth: saveJoints.implicitWidth; implicitHeight: 32
                    CollectButton {
                        id: saveJoints; parent: card.docked ? railSaveJoints : inlineSaveJoints; anchors.fill: parent
                        objectName: "saveJointAnglesButton"; glyph: "save"; small: !card.docked; leftPadding: 6
                        text: card.docked ? "保存当前关节角" : card.width >= 1120 ? "保存" : ""; font.pixelSize: card.bodySize
                        enabled: card.jointReady && !card.locked && !card.jogHeld
                        ToolTip.visible: hovered; ToolTip.text: "保存当前关节角"
                        onClicked: card.saveJointAnglesRequested()
                    }
                }
                CollectButton {
                    objectName: "moveJointAnglesButton"; text: card.compact && !card.jointTargetPending ? "移动到关节角" : "移动到目标关节角"; small: true; primary: enabled
                    Layout.fillWidth: true; leftPadding: 2; font.pixelSize: card.compact ? 11 : card.bodySize
                    implicitHeight: card.docked ? card.controlHeight : 32
                    enabled: card.canMoveJoints
                    focusPolicy: Qt.NoFocus
                    Keys.onReturnPressed: event.accepted = true
                    Keys.onEnterPressed: event.accepted = true
                    Keys.onSpacePressed: event.accepted = true
                    onClicked: card.moveJointTarget()
                }
            }
        }
        RowLayout {
            visible: card.targetDraft || card.jointTargetPending || !!card.feedback
            Layout.fillWidth: true; Layout.preferredHeight: card.docked ? Math.max(22,card.px(35)) : 18
            CollectButton {
                objectName: "useCurrentPoseButton"; small: true; text: "放弃目标"
                visible: card.targetDraft || card.jointTargetPending
                enabled: !card.locked && !card.jogHeld
                Layout.preferredHeight: card.docked ? Math.max(22,card.px(35)) : 23; font.pixelSize: card.bodySize; leftPadding: 6; rightPadding: 6
                onClicked: card.useCurrent()
            }
            HmiText {
                objectName: "jointTargetSummary"; Layout.fillWidth: true; Layout.minimumWidth: 0
                font.pixelSize: card.bodySize; color: card.targetDraft || card.jointTargetPending ? Theme.warningText : Theme.danger; elide: Text.ElideRight; wrapMode: Text.NoWrap
                text: card.feedback || (card.jointTargetPending ? "关节角目标待确认"
                      : card.editedAxis >= 0 ? "目标待确认 · " + card.axisNames[card.editedAxis] + " " + card.draftTexts[card.editedAxis]
                      : card.targetDraft ? "目标待确认" : "")
                HoverHandler { id: statusHover }
                ToolTip.visible: statusHover.hovered
                ToolTip.text: card.jointTargetPending ? card.jointTargetValues.join(", ") : text
            }
            HmiText {
                objectName: "actualPoseWhileEditing"; visible: card.targetDraft
                text: "当前 TCP (" + (card.controller.orientationMode === "euler" ? "ZYX" : "轴角") + ") " +
                      (card.poseReady ? card.actualValues.map(card.format).join(", ") : "等待位姿")
                font.pixelSize: card.smallSize; color: Theme.ink2
                elide: Text.ElideRight; wrapMode: Text.NoWrap
            }
        }
    }
}
