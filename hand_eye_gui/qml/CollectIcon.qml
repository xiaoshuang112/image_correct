import QtQuick 2.15
import "."
Canvas {
    id: icon
    property string glyph: "scan"
    onGlyphChanged: requestPaint()
    property color ink: Theme.accent
    implicitWidth: 26; implicitHeight: 26
    onInkChanged: requestPaint()
    onWidthChanged: requestPaint()
    onHeightChanged: requestPaint()
    onPaint: {
        var ctx = getContext("2d")
        ctx.reset()
        ctx.scale(width / 24, height / 24)
        ctx.strokeStyle = ink
        ctx.lineWidth = 2.0
        ctx.lineCap = "round"
        ctx.lineJoin = "round"
        ctx.fillStyle = ink
        function circle(x,y,r,solid) {
            ctx.beginPath(); ctx.arc(x,y,r,0,Math.PI*2)
            if (solid) ctx.fill(); else ctx.stroke()
        }
        function line(points) {
            ctx.beginPath(); ctx.moveTo(points[0],points[1])
            for (var i=2;i<points.length;i+=2) ctx.lineTo(points[i],points[i+1])
            ctx.stroke()
        }
        switch (glyph) {
        case "save":
            line([3,3,16,3,21,8,21,21,3,21,3,3]); line([7,21,7,13,17,13,17,21]); line([8,3,8,8,14,8]); break
        case "copy":
            ctx.strokeRect(8,8,12,13); line([5,16,3,16,3,3,15,3,15,5]); break
        case "import":
            line([4,15,4,21,20,21,20,15]); line([12,3,12,15]); line([7,10,12,15,17,10]); break
        case "folder":
            line([2,19,2,5,9,5,11,8,20,8,20,10]); line([2,19,6,12,22,12,19,19,2,19]); break
        case "camera":
            line([2,7,7,7,9,4,15,4,17,7,22,7,22,20,2,20,2,7]); circle(12,13,4); break
        case "video":
            ctx.strokeRect(2,6,13,12); line([15,10,22,6,22,18,15,14]); break
        case "pause": ctx.fillRect(6,4,4,16); ctx.fillRect(14,4,4,16); break
        case "resume": line([6,4,20,12,6,20,6,4]); break
        case "stop": ctx.fillRect(5,5,14,14); break
        case "settings":
            circle(12,12,3); circle(12,12,8)
            ctx.translate(12,12)
            for (var a=0;a<8;++a) { ctx.rotate(Math.PI/4); line([0,8,0,10]) }
            break
        case "move": line([5,3,5,18,21,18]); line([2,6,5,3,8,6]); line([18,15,21,18,18,21]); line([5,18,15,8]); break
        case "iris":
            circle(12,12,10); ctx.translate(12,12)
            for (var k=0;k<6;++k) { ctx.rotate(Math.PI/3); line([-9,-4,2,-4]) }
            break
        default:
            ctx.translate(12,12)
            for (var j=0;j<4;++j) {
                ctx.rotate(Math.PI/2); line([-9,-4,-9,-7,-7,-9,-4,-9])
            }
            if (glyph === "scan") circle(0,0,4.2,true)
        }
    }
}
