import QtQuick 2.15
import "."

Rectangle {
    id: gizmo
    property string directionX: "none"
    property string directionY: "none"
    color: Theme.overlay
    border.width: 1
    border.color: Theme.hairline
    radius: 8

    // The first preview frame can arrive after the direction settings.
    // Bind the arrows to the frame size without relying on a Canvas repaint.
    component Axis: Item {
        id: axis
        required property string direction
        required property string label
        required property color tint
        readonly property real length: Math.round(gizmo.width * 0.27)
        anchors.centerIn: parent
        visible: direction !== "none"
        rotation: direction === "up" ? -90 : direction === "down" ? 90 : direction === "left" ? 180 : 0

        Rectangle { width: axis.length; height: 2; y: -1; color: axis.tint }
        Repeater {
            model: [-35, 35]
            Rectangle {
                x: axis.length - width; y: -1; width: 8; height: 2; radius: 1
                color: axis.tint; antialiasing: true
                transformOrigin: Item.Right; rotation: modelData
            }
        }
        HmiText {
            x: axis.length + 13 - width / 2; y: -height / 2
            rotation: -axis.rotation
            text: axis.label; color: axis.tint
            font.pixelSize: 11; font.bold: true
        }
    }

    Rectangle {
        visible: axisX.visible && axisY.visible
        width: Math.round(gizmo.width * 0.08); height: width
        x: gizmo.width / 2 - (axisX.direction === "left" || axisY.direction === "left" ? width : 0)
        y: gizmo.height / 2 - (axisX.direction === "up" || axisY.direction === "up" ? height : 0)
        color: "transparent"; border.color: Theme.ink3
    }
    Axis { id: axisX; direction: gizmo.directionX; label: "X+"; tint: Theme.axisX }
    Axis { id: axisY; direction: gizmo.directionY; label: "Y+"; tint: Theme.axisY }
    Rectangle { anchors.centerIn: parent; width: 6; height: 6; radius: 3; color: Theme.accent }
}
