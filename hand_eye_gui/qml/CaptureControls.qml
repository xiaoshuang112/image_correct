import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."

CollectCard {
    id: card
    objectName: "mainControls"
    required property var root
    required property var teach
    implicitWidth: 240
    implicitHeight: 310
    readonly property bool tight: height < 410
    readonly property real factor: root.wideLayout ? Math.min(root.uiScale, width / 410, height / 720) : 0.6
    readonly property int gap: Math.max(3, Math.min(px(22), Math.floor((height - 275) / 22)))
    readonly property int meta: px(18, Theme.micro)
    readonly property int body: px(20, Theme.meta)
    readonly property var exposures: ((root.dualMode && root.activeCam === 2 ? root.controller.exposure2List : root.controller.exposureList) || "").split(/[,，;\s]+/).filter(function(v){ return v !== "" })
    padding: tight ? 8 : px(24)

    function px(size, minimum) { return Math.max(minimum || 0, Math.round(size * factor)) }

    property bool dualRaw: false
    property bool singleConfiguredRaw: false
    readonly property bool saveOriginal: saveRaw.enabled && saveRaw.checked
    property bool gridAnglesValid: false
    readonly property real diagonalOffsetMm: offsetX.acceptableInput && offsetY.acceptableInput ? Math.sqrt(Math.pow(Number(offsetX.text), 2) + Math.pow(Number(offsetY.text), 2)) : NaN
    readonly property bool gridOffsetValid: offsetX.acceptableInput && offsetY.acceptableInput && Number(offsetX.text) >= 0.1 && Number(offsetY.text) >= 0.1 && diagonalOffsetMm <= 50
    function formatPlanNumber(value) {
        var scaled = Math.round(Number(value) * 100) / 100
        if (!isFinite(scaled)) return ""
        return String(scaled)
    }
    function ninePointAngles() {
        if (!angleInputs || angleInputs.count !== 9) return []
        var values = []
        for (var i = 0; i < 9; ++i) {
            var field = angleInputs.itemAt(i)
            if (!field || !field.acceptableInput) return []
            values.push(Number(field.text))
        }
        return values
    }
    function resetNinePointAngles() {
        if (!angleInputs || angleInputs.count !== 9 || root.interactionLocked) return
        var defaults = root.controller.ninePointDefaultYawOffsets || [0, 15, -15, -20, 0, 20, 15, -15, 0]
        for (var i = 0; i < 9 && i < defaults.length; ++i) {
            var field = angleInputs.itemAt(i)
            if (field) field.text = (defaults[i] > 0 ? "+" : "") + defaults[i]
        }
        gridAnglesValid = ninePointAngles().length === 9
    }

    component OffsetField: CollectField {
        property string axis
        objectName: "ninePointOffset" + axis + "Input"
        Layout.fillWidth: true; Layout.minimumWidth: 0
        implicitHeight: card.px(56, 28)
        leftPadding: card.px(40, 24); rightPadding: leftPadding
        topPadding: 1; bottomPadding: 1
        font.pixelSize: card.px(23, 12); horizontalAlignment: TextInput.AlignHCenter
        enabled: !card.root.interactionLocked
        invalid: !acceptableInput || !card.gridOffsetValid
        validator: DoubleValidator { bottom: 0.1; top: 50; decimals: 2; locale: "C" }
        HmiText { anchors.left: parent.left; anchors.leftMargin: 6; anchors.verticalCenter: parent.verticalCenter; text: "Δ" + axis; font.pixelSize: card.meta }
        HmiText { anchors.right: parent.right; anchors.rightMargin: 6; anchors.verticalCenter: parent.verticalCenter; text: "mm"; font.pixelSize: card.meta; color: Theme.ink3 }
    }

    ColumnLayout {
        anchors.fill: parent; spacing: 0
        RowLayout {
            visible: true
            Layout.fillWidth: true; Layout.bottomMargin: card.gap
            spacing: card.px(12)
            CollectIcon { glyph: "iris"; ink: Theme.accent; implicitWidth: card.px(28, 18); implicitHeight: implicitWidth }
            HmiText { text: "采集控制"; color: Theme.ink; font.pixelSize: card.px(24, 15); font.weight: Font.DemiBold; Layout.fillWidth: true }
            CollectButton {
                objectName: "meteringButton"; small: true; text: "一键测光"
                implicitHeight: card.px(48,28); font.pixelSize: card.body; leftPadding: 6; rightPadding: 6
                enabled: root.ready && root.hasFrame && !root.interactionLocked && !teach.targetDraft && !teach.jointTargetPending
                onClicked: root.showMetering()
            }
            Rectangle {
                visible: card.width >= 300
                implicitWidth: formatText.implicitWidth + 14; implicitHeight: formatText.implicitHeight + 6
                radius: Theme.radiusSmall; color: Theme.raised
                HmiText { id: formatText; anchors.centerIn: parent; text: root.controller.imageSaveFormat.toUpperCase(); font.family: Theme.mono; font.pixelSize: card.meta }
            }
        }
        Rectangle {
            Layout.fillWidth: true; Layout.preferredHeight: card.px(66, 34)
            radius: 8; color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
            RowLayout {
                anchors.fill: parent; anchors.margins: card.px(5, 3); spacing: 2
                Repeater {
                    model: ["single", "nine", "configured"]
                    CollectButton {
                        objectName: ["singleModeButton", "ninePointModeButton", "configuredModeButton"][index]
                        text: ["单次", "九点", "按配置"][index]
                        small: true; segmented: true; selected: root.captureMode === modelData
                        Layout.fillWidth: true; Layout.fillHeight: true; Layout.preferredWidth: 1
                        font.pixelSize: card.body; enabled: !root.interactionLocked
                        onClicked: {
                            root.captureMode = modelData
                            if (modelData === "configured") configuredPreview.refresh()
                        }
                    }
                }
            }
        }

        // Only the plan expands. Switching mode or reporting progress never moves the action.
        Item {
            Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumHeight: 0
            Layout.topMargin: card.gap; Layout.bottomMargin: card.gap

            Rectangle {
                visible: root.captureMode === "single"; width: parent.width
                height: Math.min(parent.height, card.px(198, 102) + Math.max(0, Math.ceil(card.exposures.length / 3) - 1) * exposureGrid.cellHeight)
                radius: Theme.radiusControl; color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                ColumnLayout {
                    anchors.fill: parent; anchors.margins: card.px(19, 8); spacing: card.tight ? 5 : card.px(18)
                    RowLayout {
                        Layout.fillWidth: true
                        HmiText { text: "融合曝光序列 (μs)"; font.pixelSize: card.body; Layout.fillWidth: true }
                        HmiText { text: card.exposures.length + " 档"; font.pixelSize: card.meta; font.family: Theme.mono; color: Theme.accent }
                    }
                    GridView {
                        id: exposureGrid
                        Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumHeight: 0
                        boundsBehavior: Flickable.StopAtBounds; clip: true; keyNavigationEnabled: false
                        cellWidth: Math.max(1, Math.floor(width / 3)); cellHeight: card.px(62, 26)
                        model: card.exposures
                        ScrollBar.vertical: ScrollBar {}
                        delegate: Rectangle {
                            width: exposureGrid.cellWidth - card.px(7, 3); height: exposureGrid.cellHeight - 4
                            radius: Theme.radiusSmall; color: Theme.raised
                            HmiText {
                                anchors.centerIn: parent; width: parent.width - 4
                                text: modelData; font.family: Theme.mono; font.pixelSize: card.px(23, 12); color: Theme.ink
                                fontSizeMode: Text.Fit; minimumPixelSize: 9; horizontalAlignment: Text.AlignHCenter
                                wrapMode: Text.NoWrap; elide: Text.ElideRight
                            }
                        }
                    }
                    HmiText { text: "Space  /  S   快捷拍照"; font.pixelSize: card.meta }
                }
            }

            ColumnLayout {
                visible: root.ninePointMode; anchors.fill: parent; spacing: Math.floor(card.gap / 2)
                RowLayout {
                    Layout.fillWidth: true; spacing: card.px(12)
                    OffsetField { id: offsetX; axis: "X"; text: card.formatPlanNumber(root.controller.ninePointOffsetXMm) }
                    OffsetField { id: offsetY; axis: "Y"; text: card.formatPlanNumber(root.controller.ninePointOffsetYMm) }
                }
                RowLayout {
                    visible: !card.tight || !card.gridOffsetValid
                    Layout.fillWidth: true
                    HmiText {
                        objectName: "ninePointOffsetError"; visible: !card.gridOffsetValid; Layout.fillWidth: true
                        text: "偏移须 0.1～50 mm，对角 ≤50 mm"; color: Theme.warning; font.pixelSize: card.meta
                    }
                    HmiText {
                        visible: card.gridOffsetValid; Layout.fillWidth: true
                        text: "对角距基准"; font.pixelSize: card.meta; color: Theme.ink3
                    }
                    HmiText {
                        visible: card.gridOffsetValid
                        text: card.diagonalOffsetMm.toFixed(1) + " / 50 mm"
                        font.family: Theme.mono; font.pixelSize: card.meta; color: Theme.okText
                    }
                }
                RowLayout {
                    Layout.fillWidth: true
                    HmiText {
                        Layout.fillWidth: true; Layout.minimumWidth: 0
                        text: card.width < 280 ? "Rz（±20°）" : "各点 Rz 偏移（±20°）"
                        font.pixelSize: card.meta; wrapMode: Text.NoWrap; elide: Text.ElideRight
                    }
                    HmiText {
                        text: "恢复默认"; font.pixelSize: card.meta
                        color: resetMouse.containsMouse && !root.interactionLocked ? Theme.ink : Theme.accent
                        opacity: root.interactionLocked ? 0.4 : 1
                        MouseArea {
                            id: resetMouse; anchors.fill: parent; hoverEnabled: true
                            enabled: !root.interactionLocked; cursorShape: Qt.PointingHandCursor
                            onClicked: card.resetNinePointAngles()
                        }
                    }
                }

                GridLayout {
                    id: matrix; objectName: "ninePointPlan"
                    Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumHeight: 0
                    Layout.maximumHeight: card.px(262, 110); Layout.alignment: Qt.AlignTop
                    readonly property bool rulers: !card.tight && card.width >= 270
                    columns: 4; rows: 4; columnSpacing: card.px(8, 4); rowSpacing: columnSpacing
                    Repeater {
                        model: matrix.rulers ? ["−ΔX", "0", "+ΔX", "+Y", "0", "−Y"] : []
                        HmiText {
                            Layout.row: index < 3 ? 0 : index - 2
                            Layout.column: index < 3 ? index + 1 : 0
                            Layout.alignment: Qt.AlignCenter
                            text: modelData; font.family: Theme.mono; font.pixelSize: card.meta; color: Theme.ink3
                        }
                    }
                    Repeater {
                        id: angleInputs; model: root.controller.ninePointYawOffsets
                        onItemAdded: card.gridAnglesValid = card.ninePointAngles().length === 9
                        onItemRemoved: card.gridAnglesValid = card.ninePointAngles().length === 9
                        CollectField {
                            id: angleField; objectName: "ninePointAngle" + index
                            readonly property bool stepActive: root.busy && root.progressTotal === 9 && root.activeStep === (index + 1)
                            readonly property bool stepDone: root.progressTotal === 9 && root.completedSteps >= (index + 1)
                            Layout.row: Math.floor(index / 3) + 1; Layout.column: (index % 3) + 1
                            Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumWidth: 0; Layout.minimumHeight: 0
                            text: (modelData > 0 ? "+" : "") + modelData; enabled: !root.interactionLocked
                            leftPadding: card.px(21, 12); rightPadding: card.px(14, 9)
                            topPadding: 0; bottomPadding: 0
                            font.pixelSize: card.px(23, 11)
                            horizontalAlignment: TextInput.AlignHCenter; selectByMouse: true
                            invalid: !acceptableInput
                            validator: DoubleValidator { bottom: -20; top: 20; decimals: 2; notation: DoubleValidator.StandardNotation; locale: "C" }
                            onTextChanged: card.gridAnglesValid = card.ninePointAngles().length === 9
                            onAcceptableInputChanged: card.gridAnglesValid = card.ninePointAngles().length === 9
                            background: Rectangle {
                                radius: Theme.radiusSmall
                                color: angleField.stepActive ? Theme.accentSoft : angleField.stepDone ? Theme.okSoft
                                     : index === 4 ? Theme.accentSoft : Theme.surfaceAlt
                                border.width: angleField.stepActive || angleField.activeFocus || angleField.invalid ? 1.5 : 1
                                border.color: angleField.invalid ? Theme.danger
                                            : angleField.stepActive || angleField.activeFocus ? Theme.accent
                                            : angleField.stepDone ? Theme.okLine : index === 4 ? Theme.accentLine : Theme.hairline
                            }
                            HmiText {
                                anchors.left: parent.left; anchors.leftMargin: 4; anchors.top: parent.top; anchors.topMargin: 2
                                text: index + 1; font.pixelSize: card.px(14, 9); font.family: Theme.mono
                                color: angleField.stepActive ? Theme.accent : angleField.stepDone ? Theme.okText : Theme.ink3
                            }
                            HmiText { anchors.right: parent.right; anchors.rightMargin: 4; anchors.verticalCenter: parent.verticalCenter; text: "°"; font.pixelSize: card.meta; color: Theme.ink3 }
                        }
                    }
                }
            }

            ConfiguredPointPreview {
                id: configuredPreview
                visible: root.configuredPointMode; anchors.fill: parent
                controller: root.controller; locked: root.interactionLocked
                compact: card.tight; uiScale: card.factor
                activeIndex: visible && root.busy && root.progressTotal === plan.count ? root.activeStep - 1 : -1
            }
        }

        CheckBox {
            id: saveRaw; objectName: "saveRaw"
            visible: root.dualMode || root.configuredPointMode
            Layout.bottomMargin: card.gap
            checked: root.dualMode ? card.dualRaw : card.singleConfiguredRaw
            onToggled: {
                if (root.dualMode) card.dualRaw = checked
                else card.singleConfiguredRaw = checked
            }
            Layout.fillWidth: true; Layout.minimumWidth: 0; Layout.preferredHeight: card.px(26, 22)
            text: "同时保存原始融合图（RAW）"
            enabled: (root.dualMode || root.configuredPointMode) && !root.interactionLocked &&
                     (root.controller.undistortionEnabled || (root.dualMode && root.controller.undistortion2Enabled))
            padding: 0; spacing: 8; opacity: enabled ? 1 : 0.55
            indicator: Rectangle {
                implicitWidth: card.px(22, 16); implicitHeight: implicitWidth; radius: 4
                anchors.verticalCenter: parent.verticalCenter
                border.color: saveRaw.checked ? Theme.accent : Theme.ink3
                color: saveRaw.checked ? Theme.accent : Theme.surfaceAlt
                Text { anchors.centerIn: parent; text: "✓"; visible: saveRaw.checked; color: Theme.white; font.pixelSize: card.body }
            }
            contentItem: HmiText {
                text: saveRaw.text; leftPadding: saveRaw.indicator.width + 8; verticalAlignment: Text.AlignVCenter
                font.pixelSize: card.meta
            }
        }

        CollectButton {
            objectName: root.busy ? "stopButton" : root.ninePointMode ? "ninePointButton" : root.configuredPointMode ? "configuredCaptureButton" : "captureButton"
            Layout.fillWidth: true; Layout.preferredHeight: card.px(74, 42)
            font.pixelSize: card.px(24, Theme.body)
            text: root.busy ? (root.controller.motionFault ? "重试停止" : root.meterStage ? "停止测光" : "停止采集")
                  : root.ninePointMode ? (root.dualMode ? "开始双相机九点" : "开始九点采集")
                  : root.configuredPointMode && configuredPreview.changed ? "确认并开始采图"
                  : root.configuredPointMode ? (root.dualMode ? "开始双相机按配置" : "开始按配置采图")
                  : (root.dualMode ? "采集双相机图片" : "采集图片")
            glyph: root.busy ? "stop" : "camera"; primary: !root.busy; danger: root.busy; solidDanger: root.busy
            enabled: root.busy || root.ready && !teach.jogHeld &&
                     (root.captureMode === "single" || root.controller.robotConnected &&
                      (!root.ninePointMode || card.gridOffsetValid && card.gridAnglesValid) && (!root.configuredPointMode || configuredPreview.ready))
            onClicked: {
                if (root.busy) root.controller.cancelCollectionOperation()
                else if (root.ninePointMode) root.controller.captureNinePoints(Number(offsetX.text), Number(offsetY.text), card.ninePointAngles(), card.saveOriginal)
                else if (root.configuredPointMode) configuredPreview.capture(card.saveOriginal)
                else root.takePhoto()
            }
        }

        Rectangle {
            Layout.fillWidth: true; Layout.preferredHeight: 4; Layout.topMargin: Math.floor(card.gap / 3)
            opacity: root.busy || root.progressText !== "" ? 1 : 0
            radius: 2; color: Theme.raised; clip: true
            Rectangle {
                objectName: "captureProgressFill"
                height: parent.height; radius: 2
                width: Math.round(parent.width * root.progressRatio)
                color: root.controller.motionFault ? Theme.danger : root.progressFinished ? Theme.ok : Theme.accent
            }
        }

        ColumnLayout {
            objectName: "operationBrief"; Layout.fillWidth: true
            spacing: card.gap; Layout.topMargin: Math.floor(card.gap / 3)
            HmiText {
                objectName: "ninePointProgress"; Layout.fillWidth: true; Layout.minimumWidth: 0
                text: root.controller.motionFault ? "等待停止确认" : root.controller.manualMoveActive ? root.controller.manualMoveProgress
                    : root.meterStage || root.progressText || (root.captureMode === "single" ? "拍照时同步记录法兰位姿" : "机械臂将自动移动，完成后回到基准位")
                font.pixelSize: card.meta; color: root.controller.motionFault ? Theme.danger : Theme.ink2
                horizontalAlignment: Text.AlignHCenter; elide: Text.ElideRight; wrapMode: Text.NoWrap
                HoverHandler { id: progressHover }
                ToolTip.visible: progressHover.hovered && truncated; ToolTip.text: text
            }
            Rectangle { Layout.fillWidth: true; implicitHeight: 1; color: Theme.hairline }
            RowLayout {
                Layout.fillWidth: true
                Column {
                    Layout.fillWidth: true
                    HmiText { text: "已保存"; font.pixelSize: card.meta }
                    HmiText {
                        color: Theme.ink; font.family: Theme.mono; font.pixelSize: card.px(26, Theme.body)
                        text: root.dualMode && root.controller.savedGroupCount > 0
                            ? root.controller.savedGroupCount + " 组" : root.controller.savedImageCount + " 张"
                    }
                }
                Column {
                    Layout.fillWidth: true
                    HmiText { text: "最近采集"; font.pixelSize: card.meta }
                    HmiText {
                        objectName: "savedCountSummary"; text: root.controller.lastCaptureTime || "—"
                        color: Theme.ink; font.family: Theme.mono; font.pixelSize: card.px(26, Theme.body)
                    }
                }
                CollectButton {
                    glyph: "folder"; small: true; font.pixelSize: card.body; implicitHeight: card.px(56, 32); implicitWidth: implicitHeight
                    onClicked: root.controller.openCollectionFolder()
                    ToolTip.visible: hovered; ToolTip.text: "打开图片目录"
                }
            }
        }
    }
}
