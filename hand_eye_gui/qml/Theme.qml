pragma Singleton
import QtQuick 2.15
QtObject {
    readonly property color bg: "#0C0F14"
    readonly property color surface: "#171B22"
    readonly property color surfaceAlt: "#10141A"
    readonly property color raised: "#212730"
    readonly property color raisedHover: "#2B3441"
    readonly property color hairline: "#2B323D"
    readonly property color hairlineStrong: "#414D5C"
    readonly property color ink: "#F1F4F8"
    readonly property color ink2: "#ABB5C3"
    readonly property color ink3: "#929EAD"
    readonly property color accent: "#367EF0"
    readonly property color accentHover: "#2563EB"
    readonly property color accentLine: "#99367EF0"
    readonly property color accentSoft: "#28367EF0"
    readonly property color accentSelection: "#66367EF0"
    readonly property color ok: "#42D698"
    readonly property color okSoft: "#1F42D698"
    readonly property color okLine: "#6642D698"
    readonly property color okText: "#86EFAC"
    readonly property color warning: "#F59E0B"
    readonly property color warningSoft: "#22F59E0B"
    readonly property color warningLine: "#80F59E0B"
    readonly property color warningText: "#FCD34D"
    readonly property color danger: "#EF4444"
    readonly property color dangerHover: "#DC2626"
    readonly property color viewfinder: "#07090C"
    readonly property color overlay: "#D60C0F14"
    readonly property color chip: "#CC0C0F14"
    readonly property color white: "#FFFFFF"
    readonly property color axisX: "#F87171"
    readonly property color axisY: "#34D399"
    readonly property var axisColors: ["#F87171", "#34D399", "#60A5FA", "#FB923C", "#A78BFA", "#22D3EE"]
    readonly property string sans: Qt.platform.os === "windows" ? "Microsoft YaHei UI" : "Noto Sans CJK SC"
    readonly property string mono: Qt.platform.os === "windows" ? "Consolas" : "Noto Sans Mono CJK SC"
    readonly property int micro: 11
    readonly property int meta: 12
    readonly property int body: 14
    readonly property int title: 16
    readonly property int appTitle: 19
    readonly property int radiusCard: 10
    readonly property int radiusControl: 6
    readonly property int radiusSmall: 6
    readonly property int controlHeight: 40
    readonly property int padding: 18
    readonly property int pageContentWidth: 1120
    readonly property int pageCardMinHeight: 340
}
