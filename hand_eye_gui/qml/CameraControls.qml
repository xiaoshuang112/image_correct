import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."

// The same controls form a side card or two narrow bars around the preview.
Rectangle {
    id: panel
    objectName: "cameraControls"
    required property var host
    required property bool docked
    readonly property var device: host.controller
    readonly property int headerHeight: docked ? 0 : 42
    readonly property int footerHeight: docked ? 0 : host.compact ? 34 : 42
    readonly property int pad: docked ? Math.max(6, Math.round(height * 0.055)) : 9
    readonly property int body: docked ? Math.max(12, Math.round(20 * host.uiScale)) : Theme.meta
    readonly property int detail: docked ? Math.max(11, Math.round(18 * host.uiScale)) : Theme.micro
    readonly property int controlHeight: docked ? Math.max(28, Math.round(height * 0.13)) : 32
    readonly property bool roomy: docked && height >= 250
    color: docked ? Theme.surface : "transparent"
    border.width: docked ? 1 : 0
    border.color: Theme.hairline
    radius: Theme.radiusCard

    component PreviewSwitch: Rectangle {
        required property bool checked
        implicitHeight: Math.max(17, Math.round(panel.body * 1.3))
        implicitWidth: Math.round(implicitHeight * 1.85)
        radius: height / 2
        color: checked ? Theme.accent : Theme.hairlineStrong
        Rectangle {
            height: parent.height - 4; width: height; radius: height / 2
            x: parent.checked ? parent.width - width - 2 : 2; y: 2
            color: Theme.white
        }
    }

    GridLayout {
        anchors.fill: parent
        anchors.leftMargin: panel.pad; anchors.rightMargin: panel.pad
        anchors.topMargin: panel.docked ? panel.pad : 0
        anchors.bottomMargin: anchors.topMargin
        columns: 3; columnSpacing: panel.docked ? 0 : 9
        rowSpacing: panel.docked ? Math.round(panel.height * 0.045) : 0

        RowLayout {
            Layout.row: 0; Layout.column: 0; Layout.columnSpan: panel.docked ? 3 : 1
            Layout.fillWidth: true; Layout.minimumWidth: 0; Layout.fillHeight: panel.docked
            Layout.preferredHeight: panel.docked ? Math.round(panel.controlHeight * 0.7) : panel.headerHeight
            spacing: panel.docked ? 10 : 5
            Rectangle {
                visible: host.dualMode
                implicitWidth: dualSwitchRow.implicitWidth + 6; implicitHeight: dualSwitchRow.implicitHeight + 6
                radius: 6; color: Theme.surfaceAlt; border.width: 1; border.color: Theme.hairline
                Row {
                    id: dualSwitchRow; anchors.centerIn: parent; spacing: 2
                    Repeater {
                        model: 2
                        CollectButton {
                            objectName: "previewCam" + (index + 1) + "Button"
                            small: true; segmented: true; statusDot: true
                            leftPadding: 8; rightPadding: 8; font.pixelSize: panel.body
                            implicitHeight: Math.max(24, panel.body * 2)
                            text: "相机 " + (index + 1); selected: host.activeCam === index + 1
                            dotColor: !(index ? panel.device.camera2Opened : panel.device.cameraOpened) ? Theme.ink3
                                      : (index ? panel.device.camera2Healthy : panel.device.camera1Healthy) ? Theme.ok : Theme.danger
                            onClicked: panel.device.activePreviewCamera = index + 1
                        }
                    }
                }
            }
            CollectIcon {
                visible: !host.dualMode; glyph: "video"; ink: panel.docked ? Theme.accent : Theme.ink2
                implicitWidth: Math.max(18, Math.round(panel.body * 1.4)); implicitHeight: implicitWidth
            }
            HmiText {
                visible: !host.dualMode; text: "相机 1"; color: Theme.ink; font.weight: Font.DemiBold
                font.pixelSize: panel.docked ? Math.round(panel.body * 1.2) : Theme.body
            }
            Item { Layout.fillWidth: true; Layout.minimumWidth: 0 }
            Row {
                visible: host.hasFrame && (panel.docked || panel.width >= 620)
                spacing: 6
                Rectangle {
                    anchors.verticalCenter: parent.verticalCenter
                    width: Math.round(panel.body * 0.55); height: width; radius: width / 2
                    color: panel.device.previewActive ? Theme.ok : Theme.warning
                }
                HmiText {
                    font.pixelSize: panel.detail; text: panel.device.previewActive ? "实时" : "已暂停"
                    color: panel.device.previewActive ? Theme.ok : Theme.warning
                }
            }
        }

        HmiText {
            objectName: "frameMetadata"
            Layout.row: panel.docked ? 1 : 2; Layout.column: panel.docked ? 0 : 1
            Layout.columnSpan: panel.docked ? 3 : 2
            Layout.fillWidth: true; Layout.minimumWidth: 0; Layout.fillHeight: panel.docked
            Layout.preferredHeight: panel.docked ? panel.detail * 3 : panel.footerHeight
            text: host.frameMetadata
            font.pixelSize: panel.detail; font.family: Theme.mono
            verticalAlignment: Text.AlignVCenter
            horizontalAlignment: panel.docked ? Text.AlignLeft : Text.AlignRight
            maximumLineCount: panel.docked ? 2 : 1
            wrapMode: panel.docked ? Text.Wrap : Text.NoWrap
            elide: panel.docked ? Text.ElideRight : Text.ElideLeft
            HoverHandler { id: frameHover }
            ToolTip.visible: frameHover.hovered && truncated; ToolTip.text: text
        }

        RowLayout {
            Layout.row: panel.docked ? 2 : 0; Layout.column: panel.docked ? 0 : 2
            Layout.columnSpan: panel.docked ? 3 : 1
            Layout.fillWidth: panel.docked; Layout.fillHeight: panel.docked
            spacing: panel.docked ? Math.round(panel.body * 0.7) : 4
            CollectButton {
                objectName: "previewButton"; small: true; quiet: !panel.docked
                Layout.fillWidth: panel.docked; Layout.preferredWidth: 1
                Layout.minimumWidth: 32; implicitHeight: panel.controlHeight
                font.pixelSize: panel.body; leftPadding: 5
                glyph: panel.device.previewActive ? "pause" : "resume"
                text: panel.docked ? ToolTip.text : ""
                ToolTip.visible: hovered; ToolTip.text: panel.device.previewActive ? "暂停预览" : "恢复预览"
                enabled: host.anyCameraOpen && !host.interactionLocked
                onClicked: panel.device.previewActive ? panel.device.stopPreview() : panel.device.startPreview()
            }
            CollectButton {
                objectName: "expandPreview"; small: true; quiet: !panel.docked
                Layout.fillWidth: panel.docked; Layout.preferredWidth: 1
                Layout.minimumWidth: 32; implicitHeight: panel.controlHeight
                font.pixelSize: panel.body; leftPadding: 5
                glyph: "expand"; enabled: !host.interactionLocked
                text: panel.docked ? ToolTip.text : ""
                ToolTip.visible: hovered; ToolTip.text: host.expandedPreview ? "还原布局" : "放大预览"
                onClicked: host.expandedPreview = !host.expandedPreview
            }
        }

        RowLayout {
            Layout.row: panel.docked ? 3 : 0; Layout.column: panel.docked ? 0 : 1
            Layout.columnSpan: panel.docked ? 3 : 1
            Layout.fillWidth: panel.docked; Layout.fillHeight: panel.docked
            spacing: panel.docked ? 10 : 6
            HmiText { text: "去畸变"; font.pixelSize: panel.body; color: host.activeUndistortReady ? Theme.ink : Theme.ink3 }
            PreviewSwitch {
                objectName: "quickUndistortButton"
                enabled: !host.interactionLocked && host.activeUndistortReady
                checked: host.activeUndistortEnabled
                MouseArea {
                    id: undistortMouse; anchors.fill: parent; hoverEnabled: true
                    onClicked: host.activeCam === 2 ? panel.device.toggleUndistortion2() : panel.device.toggleUndistortion()
                }
                ToolTip.visible: undistortMouse.containsMouse
                ToolTip.text: host.activeUndistortStatus || "切换实时预览与采图去畸变"
            }
            Item { Layout.fillWidth: panel.docked }
            RowLayout {
                objectName: "crosshairControl"
                readonly property bool hoveredForTooltip: crosshairHover.hovered
                spacing: panel.docked ? 10 : 5
                opacity: host.crosshairSupported ? 1 : 0.4
                ToolTip.visible: crosshairHover.hovered
                ToolTip.text: host.crosshairSupported ? "显示或隐藏预览中心十字线（仅预览有效）" : "相机 2 预览不显示中心十字线（仅相机 1 支持）"
                HoverHandler { id: crosshairHover }
                HmiText { text: "十字线"; font.pixelSize: panel.body; color: host.crosshairSupported ? Theme.ink : Theme.ink3 }
                PreviewSwitch {
                    objectName: "crosshairToggle"
                    enabled: host.crosshairSupported; checked: host.crosshairVisibleOnPreview
                    MouseArea {
                        anchors.fill: parent; cursorShape: Qt.PointingHandCursor
                        onClicked: host.showCrosshair = !host.showCrosshair
                    }
                }
            }
        }

        Item { visible: !panel.docked; Layout.row: 1; Layout.column: 0; Layout.columnSpan: 3; Layout.fillHeight: true }
        ColumnLayout {
            Layout.row: panel.docked ? 4 : 2; Layout.column: 0; Layout.columnSpan: panel.docked ? 3 : 1
            Layout.fillWidth: panel.docked; Layout.fillHeight: panel.docked
            spacing: panel.roomy ? 8 : 0
            HmiText { visible: panel.roomy; text: "画面方向"; font.pixelSize: panel.detail }
            RowLayout {
                Layout.fillWidth: true; spacing: panel.docked ? 10 : 6
                HmiText { visible: !panel.docked && panel.width >= 580; text: "画面方向"; font.pixelSize: Theme.meta }
                HmiText { text: "X+"; font.family: Theme.mono; font.pixelSize: panel.body; font.weight: Font.DemiBold; color: Theme.axisX }
                DirectionSelector {
                    objectName: "previewDirectionX"; direction: panel.device.previewPositiveX
                    Layout.fillWidth: panel.docked; implicitHeight: panel.docked ? panel.controlHeight : 28; font.pixelSize: panel.body
                    onChosen: panel.device.setPreviewDirections(value, panel.device.previewPositiveY)
                }
                HmiText { text: "Y+"; font.family: Theme.mono; font.pixelSize: panel.body; font.weight: Font.DemiBold; color: Theme.axisY }
                DirectionSelector {
                    objectName: "previewDirectionY"; direction: panel.device.previewPositiveY
                    Layout.fillWidth: panel.docked; implicitHeight: panel.docked ? panel.controlHeight : 28; font.pixelSize: panel.body
                    perpendicularTo: panel.device.previewPositiveX; restrictPerpendicular: true
                    onChosen: panel.device.setPreviewDirections(panel.device.previewPositiveX, value)
                }
            }
        }
    }
}
