import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."

Dialog {
    id: panel
    objectName: "meteringDialog"
    required property var host
    required property var preview
    readonly property var device: host.controller
    readonly property var report: device.metering || ({})
    readonly property bool review: !!report.review
    readonly property bool moving: scan.checked && !review
    property rect first: Qt.rect(.2,.2,.6,.6)
    property rect second: Qt.rect(.2,.2,.6,.6)
    readonly property rect roi: host.activeCam === 1 ? first : second
    function setRegion(value) {
        if (host.activeCam === 1) first = value
        else second = value
    }
    function prepare() {
        scan.checked = false
        approved.checked = false
        light.currentIndex = device.meteringLightCamera || (host.dualMode ? 3 : 0)
        open()
    }
    onReviewChanged: {
        if (review) { approved.checked = false; open() }
        else if (visible) close()
    }
    anchors.centerIn: parent
    width: Math.min(660, host.width - 36)
    padding: 18
    modal: true
    focus: true
    closePolicy: review ? Popup.NoAutoClose : Popup.CloseOnEscape
    background: Rectangle { color: Theme.surface; border.color: Theme.hairlineStrong; radius: Theme.radiusCard }
    contentItem: ColumnLayout {
        spacing: 12
        RowLayout {
            Layout.fillWidth: true
            HmiText {
                Layout.fillWidth: true
                text: panel.review ? "测光完成" : "一键测光"
                color: Theme.ink; font.pixelSize: 19; font.weight: Font.DemiBold
            }
            HmiText { text: "单曝光  ·  保留融合曝光序列"; font.pixelSize: Theme.meta }
        }
        ColumnLayout {
            visible: !panel.review; spacing: 10
            RowLayout {
                spacing: 12
                HmiText { text: "测光区域"; color: Theme.ink }
                Repeater {
                    model: panel.host.dualMode ? 2 : 0
                    CollectButton {
                        small: true; text: "相机 " + (index+1); selected: panel.host.activeCam === index+1
                        onClicked: panel.device.activePreviewCamera = index+1
                    }
                }
                HmiText { Layout.fillWidth: true; text: "拖动框选工件"; font.pixelSize: Theme.meta }
                CollectButton { small: true; quiet: true; text: "恢复居中"; onClicked: panel.setRegion(Qt.rect(.2,.2,.6,.6)) }
            }
            Rectangle {
                Layout.fillWidth: true; Layout.preferredHeight: Math.min(252, panel.host.height*.29)
                color: Theme.viewfinder; radius: Theme.radiusControl
                Image {
                    id: live
                    anchors.fill: parent; cache: false; fillMode: Image.PreserveAspectFit
                    source: panel.visible && !panel.review ? panel.preview.source : ""
                    MouseArea {
                        id: crop
                        anchors.centerIn: parent
                        width: live.paintedWidth; height: live.paintedHeight
                        cursorShape: Qt.CrossCursor
                        property point origin
                        function normalized(x,y) { return Qt.point(Math.max(0,Math.min(1,x/width)),Math.max(0,Math.min(1,y/height))) }
                        onPressed: origin = normalized(mouse.x,mouse.y)
                        onPositionChanged: {
                            if (!pressed) return
                            var p = normalized(mouse.x,mouse.y)
                            var w = Math.abs(p.x-origin.x), h = Math.abs(p.y-origin.y)
                            if (w>=.05 && h>=.05) panel.setRegion(Qt.rect(Math.min(p.x,origin.x),Math.min(p.y,origin.y),w,h))
                        }
                        Rectangle {
                            x: panel.roi.x*parent.width; y: panel.roi.y*parent.height
                            width: panel.roi.width*parent.width; height: panel.roi.height*parent.height
                            border.width: 2; border.color: Theme.ok; color: "#1242D698"
                        }
                    }
                }
            }
            RowLayout {
                spacing: 12
                HmiText { text: "共享光源"; color: Theme.ink }
                CompactSelector {
                    id: light; objectName: "meteringLight"
                    Layout.preferredWidth: 165; Layout.preferredHeight: 34
                    model: panel.host.dualMode ? ["保持亮度", "相机 1 · Line2", "相机 2 · Line2", "自动识别共享光源"] : ["保持亮度","相机 1 · Line2"]
                }
                HmiText { text: light.currentIndex === 3 ? "短暂逐路调暗，检测两目响应" : "只选择已接入光源的输出端"; font.pixelSize: Theme.meta }
            }
            RowLayout {
                CollectButton {
                    id: scan; objectName: "meteringScan"; small: true; checkable: true
                    enabled: panel.device.robotConnected
                    selected: checked; text: checked ? "✓ 自动调高" : "自动调高"
                    onCheckedChanged: approved.checked = false
                }
                HmiText { text: panel.moving ? "BASE Z   粗调 5 mm   ·   精调 1 mm" : "原高度测光，机械臂保持不动" }
            }
            RowLayout {
                visible: panel.moving
                HmiText { text: "向下 (mm)" }
                CompactSelector { id: down; model: ["0","5","10","15","20","25","30"]; currentIndex: 6; onActivated: approved.checked = false }
                HmiText { text: "向上 (mm)" }
                CompactSelector { id: up; model: down.model; currentIndex: 6; onActivated: approved.checked = false }
            }
            CheckBox {
                id: approved; objectName: "meteringApproved"; visible: panel.moving
                text: "已现场核对升降空间、工具和线缆，全程监护。停止后不自动回位"
                indicator: Rectangle {
                    implicitWidth: 21; implicitHeight: 21; radius: 4
                    anchors.verticalCenter: parent.verticalCenter
                    border.color: approved.checked ? Theme.accent : Theme.ink3
                    color: approved.checked ? Theme.accent : Theme.surfaceAlt
                    HmiText { anchors.centerIn: parent; text: approved.checked ? "✓" : ""; color: Theme.white }
                }
                contentItem: HmiText { text: approved.text; leftPadding: 34; color: Theme.warningText; verticalAlignment: Text.AlignVCenter }
            }
            RowLayout {
                Item { Layout.fillWidth: true }
                CollectButton { text: "取消"; quiet: true; onClicked: panel.close() }
                CollectButton {
                    objectName: "meteringStart"; primary: true
                    text: panel.moving ? "开始升降测光" : "开始测光"
                    enabled: panel.host.ready && panel.host.hasFrame && (!panel.moving ||
                        (panel.device.robotConnected && approved.checked && (down.currentIndex || up.currentIndex)))
                    onClicked: {
                        panel.device.startMetering(light.currentIndex === 3 ? -1 : light.currentIndex, panel.moving ? Number(down.currentText) : 0,
                            panel.moving ? Number(up.currentText) : 0, approved.checked, panel.first, panel.second)
                        panel.close()
                    }
                }
            }
        }
        ColumnLayout {
            visible: panel.review; spacing: 10
            HmiText {
                text: !panel.review ? "" : (panel.report.height === undefined || panel.report.height === null ? "原高度"
                    : "法兰 Z " + Number(panel.report.height).toFixed(2) + " mm（偏移 " + panel.report.offset + " mm）")
                    + "    ·    共享光源 " + (panel.report.pulse ? panel.report.pulse/5+"%  ·  相机 "+panel.report.source+" Line2" : "未调整")
                color: Theme.okText
            }
            Repeater {
                model: panel.review ? panel.report.eyes : []
                ColumnLayout {
                    id: eye
                    property var dataRow: modelData
                    Layout.fillWidth: true
                    HmiText {
                        text: "相机 " + (index+1) + "     " + modelData.us + " μs     增益 " + Number(modelData.gain).toFixed(2)
                            + "     画质 " + (100*modelData.score).toFixed(1)
                        color: Theme.ink
                    }
                    RowLayout {
                        Repeater {
                            model: [eye.dataRow.before,eye.dataRow.after]
                            Image {
                                Layout.fillWidth: true; Layout.preferredWidth: 1
                                Layout.preferredHeight: Math.min(160, panel.host.height*.22)
                                source: modelData; fillMode: Image.PreserveAspectFit; cache: false
                                HmiText { text: index ? "测光后" : "测光前"; color: Theme.white; padding: 4
                                    Rectangle { anchors.fill: parent; color: Theme.chip; z: -1 }
                                }
                            }
                        }
                    }
                }
            }
            RowLayout {
                CollectButton { text: "恢复成像参数"; quiet: true; onClicked: panel.device.cancelCollectionOperation() }
                Item { Layout.fillWidth: true }
                CollectButton { text: "仅本次使用"; onClicked: panel.device.acceptMetering(false) }
                CollectButton { text: "保存配置"; primary: true; onClicked: panel.device.acceptMetering(true) }
            }
        }
    }
}
