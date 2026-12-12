import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."
CollectCard {
    id: card
    objectName: "tcpTeachCard"
    property var controller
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
    readonly property bool targetReady: flange ? controller.robotConnected : poseReady
    readonly property bool choosing: typeDialog.visible
    readonly property bool compact: width < 940
    readonly property int actionsWidth: compact ? 146 : width < 1120 ? 194 : 232
    readonly property int headingWidth: compact ? 40 : 52
    readonly property bool jointTargetPending: jointTargetValues.length === 6
    readonly property bool jointReady: controller.robotConnected && controller.jointAnglesReady
                                       && controller.jointAngleValues.length === 6
    readonly property bool canMoveJoints: jointReady && jointTargetPending && !locked && !jogHeld && pageVisible && windowReady
    property bool targetDraft: false
    property var draftTexts: []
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
    readonly property bool canJog: poseReady && !targetDraft && !jointTargetPending && !choosing && !locked && !jogHeld && speedsValid && windowReady && pageVisible
    readonly property string reason: controller.motionFault ? "停止尚未确认，请重试停止" : locked ? controller.manualMoveProgress || "操作进行中" : !controller.robotConnected ? "连接机器人后可示教" : !controller.selectedTcp ? "请选择 TCP 工具" : !poseReady ? controller.tcpPoseStatus || "位姿已过期，等待新数据" : !speedsValid ? "请填写有效的手动速度" : targetDraft ? parsed.valid ? "目标待执行 · 长按微调已暂停" : "请输入六个有效目标数值" : "长按 ± 250 ms 开始微调，松开停止 · BASE"
    padding: compact ? 8 : 12
    implicitWidth: 480
    implicitHeight: (compact ? 150 : 174) + (targetDraft || jointTargetPending || feedback ? 25 : 0)
    function format(value) { return Number(value).toFixed(2) }
    function beginEdit(axis, value) {
        if (importedKind || jointTargetPending) return
        var next = targetDraft ? draftTexts.slice() : actualValues.map(function(v) { return Number(v).toString() })
        while (next.length < 6) next.push("")
        next[axis] = value
        draftTexts = next; targetDraft = true; feedback = ""
    }
    function clearTarget() {
        targetDraft = false; draftTexts = []; importedKind = ""; jointTargetValues = []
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
                    text: "当前 TCP"; objectName: "chooseCurrentTcp"; enabled: card.poseReady
                    onClicked: { card.loadPose(card.pendingCoordinates, "tcp", card.controller.selectedTcp); typeDialog.accept() }
                }
            }
        }
    }
    ColumnLayout {
        anchors.fill: parent; spacing: card.compact ? 4 : 7
        // Row 1: Unified TCP selector + Save + Speed & presets + Orientation mode + Live/Draft badge
        RowLayout {
            objectName: "teachSpeedRow"; Layout.fillWidth: true; Layout.preferredHeight: 30; spacing: card.narrow ? 4 : 6
            HmiText { visible: !card.compact; text: "机器人示教"; color: Theme.ink; font.weight: Font.DemiBold; font.pixelSize: 15; Layout.rightMargin: 8 }
            TcpSelector {
                id: tcpSelector; objectName: "tcpSelector"; controller: card.controller
                Layout.preferredWidth: card.narrow ? 110 : 154; Layout.preferredHeight: 30; implicitHeight: 30
                enabled: !card.locked && !card.jogHeld && card.controller.robotConnected && card.controller.tcpNames.length > 0
            }
            CollectButton {
                objectName: "refreshTcpButton"; text: "↻"; font.pixelSize: 18; small: true; quiet: true
                Layout.preferredHeight: 30; implicitHeight: 30; leftPadding: card.narrow ? 6 : 8; rightPadding: card.narrow ? 6 : 8
                enabled: !card.locked && !card.jogHeld && card.controller.robotConnected
                ToolTip.visible: hovered; ToolTip.text: "刷新 TCP 工具列表"
                onClicked: card.controller.refreshTcpTools()
            }
            Item { Layout.fillWidth: true }
            HmiText { text: "平移"; font.pixelSize: Theme.meta }
            CollectField {
                id: linearSpeed; objectName: "manualLinearSpeedInput"
                Layout.preferredWidth: card.narrow ? 42 : 52; Layout.preferredHeight: 30; implicitHeight: 30
                font.pixelSize: Theme.meta; leftPadding: 4; rightPadding: 4; horizontalAlignment: TextInput.AlignHCenter
                text: String(card.controller.manualLinearSpeedMmS); enabled: !card.locked && !card.jogHeld
                validator: DoubleValidator { bottom: 1; top: 1000; decimals: 2; locale: "C" }
                invalid: !acceptableInput
                onEditingFinished: if (card.speedsValid) card.controller.setManualSpeeds(Number(text), Number(angularSpeed.text))
            }
            HmiText { text: "mm/s"; font.pixelSize: Theme.micro; color: Theme.ink3 }
            // Quick speed presets (visible on spacious screens)
            Rectangle {
                visible: card.wide
                Layout.preferredHeight: 26; implicitWidth: presetRow.implicitWidth + 6
                radius: 6; color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                Row {
                    id: presetRow; anchors.centerIn: parent; spacing: 2
                    Repeater {
                        model: [{label: "慢", spd: 2}, {label: "中", spd: 10}, {label: "快", spd: 50}]
                        Rectangle {
                            property bool active: Number(linearSpeed.text) === modelData.spd
                            width: 24; height: 20; radius: 4
                            color: active ? Theme.accentSoft : presetMouse.containsMouse ? Theme.raisedHover : "transparent"
                            border.width: active ? 1 : 0; border.color: Theme.accentLine
                            HmiText { anchors.centerIn: parent; text: modelData.label; font.pixelSize: Theme.micro; color: parent.active ? Theme.ink : Theme.ink2 }
                            MouseArea {
                                id: presetMouse; anchors.fill: parent; hoverEnabled: true
                                enabled: !card.locked && !card.jogHeld
                                onClicked: card.applyLinearPreset(modelData.spd)
                            }
                            ToolTip.visible: presetMouse.containsMouse; ToolTip.text: "设为 " + modelData.spd + " mm/s"
                        }
                    }
                }
            }
            HmiText { visible: card.width >= 740; text: "旋转"; font.pixelSize: Theme.meta }
            CollectField {
                id: angularSpeed; objectName: "manualAngularSpeedInput"
                Layout.preferredWidth: card.narrow ? 36 : 46; Layout.preferredHeight: 30; implicitHeight: 30
                font.pixelSize: Theme.meta; leftPadding: 4; rightPadding: 4; horizontalAlignment: TextInput.AlignHCenter
                text: String(card.controller.manualAngularSpeedDegS); enabled: !card.locked && !card.jogHeld
                validator: DoubleValidator { bottom: 0.1; top: 180; decimals: 2; locale: "C" }
                invalid: !acceptableInput
                ToolTip.visible: hovered; ToolTip.text: "用于长按旋转微调；移动到输入坐标时使用平移速度，由机器人规划姿态变化"
                onEditingFinished: if (card.speedsValid) card.controller.setManualSpeeds(Number(linearSpeed.text), Number(text))
            }
            HmiText { text: "°/s"; font.pixelSize: Theme.micro; color: Theme.ink3 }
            CompactSelector {
                objectName: "orientationModeSelector"
                Layout.preferredWidth: 112; Layout.preferredHeight: 30; implicitHeight: 30
                font.family: Theme.sans; font.pixelSize: Theme.meta
                model: ["轴角", "欧拉角 ZYX"]; currentIndex: card.controller.orientationMode === "euler" ? 1 : 0
                enabled: !card.locked && !card.jogHeld && (!card.targetDraft || card.parsed.valid)
                onActivated: {
                    card.changeMode(currentIndex === 1 ? "euler" : "axis")
                    // A rejected conversion does not change the controller, so
                    // its NOTIFY cannot restore a user-modified ComboBox index.
                    currentIndex = Qt.binding(function() { return card.controller.orientationMode === "euler" ? 1 : 0 })
                }
            }
            CollectButton {
                objectName: "importCoordinatesButton"; text: "导入坐标"; small: true; glyph: "import"
                enabled: !card.locked && !card.jogHeld && !card.controller.coordinatesImporting
                onClicked: card.controller.chooseCoordinateFile()
            }
            CollectButton {
                objectName: "teachStopButton"
                text: card.controller.motionFault ? "重试停止" : "停止"; small: true
                glyph: "stop"; danger: true; solidDanger: card.locked || card.jogHeld || card.controller.motionFault
                Layout.preferredHeight: 30; implicitHeight: 30; leftPadding: 10; rightPadding: 10
                enabled: card.locked || card.jogHeld
                onClicked: { card.stopJog(); card.controller.cancelCollectionOperation() }
            }
        }
        Rectangle { Layout.fillWidth: true; implicitHeight: 1; color: Theme.hairline }
        RowLayout {
            objectName: "teachAxes"; Layout.fillWidth: true; Layout.fillHeight: true; spacing: card.compact ? 4 : 8
            Column {
                Layout.preferredWidth: card.headingWidth
                HmiText { text: card.flange ? "法兰" : "TCP"; color: card.targetDraft ? Theme.warningText : Theme.ink; font.weight: Font.DemiBold }
                HmiText { text: card.targetDraft ? "目标" : "BASE"; font.pixelSize: Theme.micro }
            }
            Repeater {
                model: ["X", "Y", "Z", "Rx", "Ry", "Rz"]
                ColumnLayout {
                    id: axisCard; property int axis: index
                    readonly property int buttonWidth: Math.max(16, Math.min(34, Math.floor((width - 50)/2)))
                    Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0; spacing: 3
                    Row {
                        Layout.alignment: Qt.AlignHCenter; spacing: 5
                        HmiText { text: modelData; font.family: Theme.mono; font.pixelSize: 12; color: Theme.ink }
                        HmiText { text: index < 3 ? "mm" : "°"; font.pixelSize: 11; color: Theme.ink3 }
                    }
                    Item {
                        Layout.fillWidth: true; Layout.preferredHeight: card.compact ? 29 : 34
                        CollectField {
                            objectName: "tcpAxis" + axisCard.axis
                            anchors.fill: parent; anchors.leftMargin: axisCard.buttonWidth - 1; anchors.rightMargin: anchors.leftMargin
                            text: card.importedKind ? card.format(card.draftTexts[axisCard.axis])
                                  : card.targetDraft ? (card.draftTexts[axisCard.axis] || "") : card.poseReady ? card.format(card.actualValues[axisCard.axis]) : "—"
                            horizontalAlignment: TextInput.AlignHCenter
                            font.family: Theme.mono; font.pixelSize: width < 62 ? 11 : width < 75 ? 13 : 14
                            padding: 1; leftPadding: 1; rightPadding: 1
                            enabled: !card.locked && !card.jogHeld && (card.poseReady || card.targetDraft)
                            readOnly: !!card.importedKind || card.jointTargetPending
                            draft: card.targetDraft
                            invalid: card.targetDraft && (text.trim() === "" || !isFinite(Number(text)))
                            onTextEdited: card.beginEdit(axisCard.axis, text)
                            Keys.onReturnPressed: event.accepted = true
                            Keys.onEnterPressed: event.accepted = true
                            Keys.onSpacePressed: event.accepted = true
                            ToolTip.visible: hovered
                            ToolTip.text: card.targetDraft ? "目标 · " + card.draftTexts[axisCard.axis] : "当前坐标 · 编辑后冻结六个目标值"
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
                                color: joggingNow ? Theme.accentSoft : jogArea.containsMouse ? Theme.raisedHover : Theme.raised
                                border.width: 1
                                border.color: ownHold ? Theme.accent : jogArea.containsMouse ? Theme.hairlineStrong : Theme.hairline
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
                                HmiText { anchors.centerIn: parent; text: sign < 0 ? "−" : "+"; font.pixelSize: 18; color: jog.ownHold ? Theme.white : Theme.ink }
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
                Layout.minimumWidth: card.actionsWidth; Layout.maximumWidth: card.actionsWidth; Layout.alignment: Qt.AlignBottom; spacing: 4
                CollectButton {
                    id: copyPose; objectName: "copyPoseButton"; small: true; glyph: "copy"; leftPadding: 6
                    enabled: card.poseReady
                    ToolTip.visible: hovered; ToolTip.text: "复制当前 TCP 坐标"
                    onClicked: card.controller.copyCurrentTcpCoordinates(card.controller.orientationMode)
                }
                CollectButton {
                    objectName: "savePoseButton"; text: card.width >= 1120 ? "保存" : ""; glyph: "save"; small: true; leftPadding: 6
                    enabled: !card.locked && !card.jogHeld && card.tcpReady && !card.flange
                    ToolTip.visible: hovered; ToolTip.text: "保存当前 TCP"
                    onClicked: card.savePoseRequested()
                }
                CollectButton {
                    objectName: "manualMoveButton"; small: true; primary: enabled
                    text: card.flange ? "移动到目标法兰" : card.importedKind ? "移动到目标 TCP" : "移动到坐标"
                    Layout.fillWidth: true; leftPadding: 3; font.pixelSize: card.compact ? 11 : 12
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
            objectName: "jointAxes"; Layout.fillWidth: true; spacing: card.compact ? 4 : 8
            HmiText { text: "关节角"; Layout.preferredWidth: card.headingWidth; color: Theme.ink; font.pixelSize: 13; font.weight: Font.DemiBold }
            Repeater {
                model: 6
                Column {
                    Layout.fillWidth: true; Layout.preferredWidth: 1; Layout.minimumWidth: 0
                    Row {
                        anchors.horizontalCenter: parent.horizontalCenter; spacing: card.compact ? 2 : 5
                        HmiText { text: "J" + (index + 1); font.family: Theme.mono; font.pixelSize: Theme.micro }
                        HmiText {
                            objectName: "jointAxis" + index; font.family: Theme.mono; font.pixelSize: card.compact ? 11 : 13
                            color: card.jointReady ? Theme.ink : Theme.ink3
                            text: card.jointReady ? card.format(card.controller.jointAngleValues[index]) : "—"
                        }
                        HmiText { text: "°"; font.pixelSize: 11 }
                    }
                    HmiText {
                        objectName: "jointTargetAxis" + index; visible: card.jointTargetPending
                        anchors.horizontalCenter: parent.horizontalCenter
                        text: card.jointTargetPending ? "目标 " + card.format(card.jointTargetValues[index]) : ""
                        font.pixelSize: 11; color: Theme.warningText
                    }
                }
            }
            RowLayout {
                Layout.minimumWidth: card.actionsWidth; Layout.maximumWidth: card.actionsWidth; spacing: 4
                Item { Layout.preferredWidth: copyPose.implicitWidth }
                CollectButton {
                    objectName: "saveJointAnglesButton"; glyph: "save"; text: card.width >= 1120 ? "保存" : ""; small: true; leftPadding: 6
                    enabled: card.jointReady && !card.locked && !card.jogHeld
                    ToolTip.visible: hovered; ToolTip.text: "保存当前关节角"
                    onClicked: card.saveJointAnglesRequested()
                }
                CollectButton {
                    objectName: "moveJointAnglesButton"; text: card.compact && !card.jointTargetPending ? "移动到关节角" : "移动到目标关节角"; small: true; primary: enabled
                    Layout.fillWidth: true; leftPadding: 2; font.pixelSize: card.compact ? 11 : 12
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
            Layout.fillWidth: true; Layout.preferredHeight: 18
            CollectButton {
                objectName: "useCurrentPoseButton"; small: true; text: "放弃目标"
                visible: card.targetDraft || card.jointTargetPending
                enabled: !card.locked && !card.jogHeld
                Layout.preferredHeight: 23; leftPadding: 6; rightPadding: 6
                onClicked: card.useCurrent()
            }
            HmiText {
                objectName: "jointTargetSummary"; Layout.fillWidth: true; Layout.minimumWidth: 0
                font.pixelSize: 12; color: card.targetDraft || card.jointTargetPending ? Theme.warningText : Theme.danger; elide: Text.ElideRight; wrapMode: Text.NoWrap
                text: card.feedback || (card.jointTargetPending ? "关节角目标待确认" : card.targetDraft ? "目标待确认" : "")
                HoverHandler { id: statusHover }
                ToolTip.visible: statusHover.hovered
                ToolTip.text: card.jointTargetPending ? card.jointTargetValues.join(", ") : text
            }
            HmiText {
                objectName: "actualPoseWhileEditing"; visible: card.targetDraft
                text: "当前 TCP (" + (card.controller.orientationMode === "euler" ? "ZYX" : "轴角") + ") " +
                      (card.poseReady ? card.actualValues.map(card.format).join(", ") : "等待位姿")
                font.pixelSize: 11; color: Theme.ink2
                elide: Text.ElideRight; wrapMode: Text.NoWrap
            }
        }
    }
}
