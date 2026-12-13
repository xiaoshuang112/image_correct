import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "."

ColumnLayout {
    id: panel
    property var controller
    property bool locked: false
    property bool compact: false
    property real uiScale: 1
    property int activeIndex: -1
    property var plan: ({count: 0, error: ""})
    property bool changed: false
    readonly property var axes: plan.axes || []
    readonly property var labels: ["X", "Y", "Z", "Rx", "Ry", "Rz"]
    readonly property bool cards: axes.length === 0 || (axes.length === 1 && axes[0] === 5)
    readonly property bool split: axes.length > 3
    readonly property var groups: split ? [axes.filter(function(i) { return i < 3 }),
                                             axes.filter(function(i) { return i >= 3 })] : [axes]
    readonly property bool ready: !!plan.revision && !plan.error && plan.count > 0
    readonly property int pointWidth: Math.max(40, Math.round(60 * uiScale))
    readonly property int body: Math.max(12, Math.round(18 * uiScale))
    readonly property int meta: Math.max(11, Math.round(16 * uiScale))
    spacing: compact ? 3 : Math.round(12 * uiScale)

    function load(summary, changedOnDisk) {
        plan = summary
        changed = changedOnDisk && ready
        grid.positionViewAtBeginning()
    }
    function refresh() { load(controller.configuredPointSummary(), false) }
    function capture(saveOriginal) {
        if (locked || !ready) return
        controller.captureConfiguredPoints(saveOriginal, plan.revision)
        if (controller.collectionBusy) changed = false
    }
    function signedValue(v) { return (v > 0 ? "+" : "") + String(v) }
    function label(i) { return labels[i] + (i < 3 ? " mm" : " °") }
    onActiveIndexChanged: if (activeIndex >= 0) grid.positionViewAtIndex(activeIndex, GridView.Contain)

    Connections {
        target: panel.controller
        function onConfiguredPreviewChanged(summary) { panel.load(summary, true) }
    }
    RowLayout {
        Layout.fillWidth: true
        ColumnLayout {
            Layout.fillWidth: true; Layout.minimumWidth: 0
            HmiText {
                visible: !panel.changed || !panel.compact
                text: "move_tcp_points.json"; font.family: Theme.mono; font.pixelSize: panel.body; color: Theme.ink
                Layout.fillWidth: true; Layout.minimumWidth: 0; elide: Text.ElideRight; wrapMode: Text.NoWrap
            }
            HmiText {
                objectName: "configuredChangedNotice"; visible: panel.changed
                text: "文件已更新，请核对后再次开始"; color: Theme.warningText; font.pixelSize: panel.body
            }
        }
        CollectButton {
            objectName: "reloadConfiguredPoints"; text: "↻"; quiet: true; small: true
            leftPadding: 5; implicitHeight: compact ? 22 : panel.body * 2
            font.pixelSize: Math.round(panel.body * 1.4); enabled: !panel.locked
            ToolTip.visible: hovered; ToolTip.delay: 500; ToolTip.text: "重新读取点位"
            onClicked: panel.refresh()
        }
    }
    RowLayout {
        Layout.fillWidth: true
        HmiText {
            visible: panel.ready; font.pixelSize: panel.body
            text: !panel.axes.length ? "基准位" : panel.cards ? "Rz 偏移" : panel.split ? "平移 mm · 旋转 °" : "相对基准位"
        }
        HmiText {
            objectName: "configuredPointSummary"; Layout.fillWidth: true; Layout.minimumWidth: 0
            text: panel.plan.error || panel.plan.count + " 个点位"
            font.pixelSize: panel.body; color: panel.plan.error ? Theme.warningText : Theme.ink2
            horizontalAlignment: panel.plan.error ? Text.AlignLeft : Text.AlignRight
            maximumLineCount: 3; elide: Text.ElideRight
            HoverHandler { id: hover }
            ToolTip.visible: hover.hovered && truncated; ToolTip.text: text
        }
    }
    Row {
        visible: panel.ready && !panel.cards && !panel.split
        HmiText { width: panel.pointWidth; text: "点位"; horizontalAlignment: Text.AlignHCenter; font.pixelSize: panel.meta }
        Repeater {
            model: panel.axes
            HmiText {
                objectName: "configuredHeader" + index
                width: (grid.cellWidth - panel.pointWidth - 4) / panel.axes.length
                text: panel.label(modelData); horizontalAlignment: Text.AlignHCenter; font.pixelSize: panel.meta
            }
        }
    }
    GridView {
        id: grid; objectName: "configuredGrid"
        Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumHeight: 0
        clip: true; boundsBehavior: Flickable.StopAtBounds; keyNavigationEnabled: false
        cellWidth: Math.max(1, Math.floor((width - 6) / (panel.cards ? 4 : 1)))
        cellHeight: panel.cards || panel.split ? (panel.compact ? 46 : panel.body * 4 + 4) : panel.body * 3
        model: panel.plan.points || []
        ScrollBar.vertical: ScrollBar {
            width: 5; padding: 0; policy: grid.contentHeight > grid.height ? ScrollBar.AlwaysOn : ScrollBar.AlwaysOff
            contentItem: Rectangle { radius: 2; implicitWidth: 5; color: parent.pressed ? Theme.accent : Theme.hairlineStrong }
        }
        delegate: Item {
            id: entry
            objectName: "configuredPoint" + index
            width: grid.cellWidth; height: grid.cellHeight
            readonly property bool active: panel.activeIndex === index
            readonly property var offsets: modelData.offsets
            readonly property bool atOrigin: offsets.every(function(v) { return v === 0 })
            readonly property string name: "P" + modelData.number
            HoverHandler { id: pointHover }
            ToolTip.visible: pointHover.hovered; ToolTip.delay: 350
            ToolTip.text: name + (atOrigin ? " · 基准位" : "") + "\n" + offsets.map(function(v, i) {
                return panel.labels[i] + " " + panel.signedValue(v) + (i < 3 ? " mm" : "°")
            }).join("  ")
            Rectangle {
                width: parent.width - 4; height: parent.height - 4; radius: 5
                color: entry.active ? Theme.accentSoft : Theme.raised
                border.color: entry.active ? Theme.accent : "transparent"
                Column {
                    anchors.left: parent.left; anchors.verticalCenter: parent.verticalCenter
                    width: panel.cards ? parent.width : panel.pointWidth
                    HmiText {
                        width: parent.width; text: entry.name; horizontalAlignment: Text.AlignHCenter
                        font.family: Theme.mono; font.pixelSize: panel.cards || entry.atOrigin ? panel.meta : panel.body
                        color: entry.active ? Theme.white : Theme.ink2; elide: Text.ElideRight; wrapMode: Text.NoWrap
                    }
                    HmiText {
                        visible: panel.cards || entry.atOrigin; width: parent.width; horizontalAlignment: Text.AlignHCenter
                        text: entry.atOrigin ? "基准位" : panel.signedValue(entry.offsets[5]) + "°"
                        font.pixelSize: panel.cards ? panel.body : panel.meta; color: Theme.ink; font.weight: Font.DemiBold
                        fontSizeMode: Text.Fit; minimumPixelSize: 9; elide: Text.ElideRight; wrapMode: Text.NoWrap
                    }
                }
                Column {
                    visible: !panel.cards; x: panel.pointWidth; width: parent.width - x
                    anchors.verticalCenter: parent.verticalCenter; spacing: 2
                    Repeater {
                        model: panel.cards ? [] : panel.groups
                        Row {
                            id: line; width: parent.width
                            readonly property var columns: modelData
                            Repeater {
                                model: line.columns
                                HmiText {
                                    width: line.width / line.columns.length
                                    text: (panel.split ? panel.labels[modelData] + " " : "") + panel.signedValue(entry.offsets[modelData])
                                    horizontalAlignment: Text.AlignHCenter; wrapMode: Text.NoWrap; elide: Text.ElideRight
                                    font.family: Theme.mono; font.pixelSize: panel.body
                                    fontSizeMode: Text.Fit; minimumPixelSize: 10
                                    color: entry.active || entry.offsets[modelData] !== 0 ? Theme.ink : Theme.ink3
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
