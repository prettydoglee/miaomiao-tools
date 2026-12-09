import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Window

Window {
    id: chart
    objectName: "historyWindow"
    required property var viewer
    transientParent: viewer
    title: "姿态与角速度曲线"
    width: 840; height: 470
    minimumWidth: 560; minimumHeight: 340
    color: "#101a22"
    property int channel: 0
    readonly property var names: ["滚转角", "俯仰角", "航向角", "角速度 p", "角速度 q", "角速度 r"]
    readonly property string unit: channel < 3 ? "°" : "°/s"
    property var trace: ({status: "", lines: [], count: 0})
    property var cursor: ({})
    function selectSource() {
        if (!viewer.historyProvider) return
        viewer.historyProvider.selectSource(viewer.replayFile, viewer.shownVehicle)
        cursor = ({})
        refresh()
    }
    function openMetric(index) {
        channel = index
        show()
        raise()
        requestActivate()
        selectSource()
    }
    function refresh() {
        if (!visible || !viewer.historyProvider) return
        const next = viewer.historyProvider.frame(channel, Math.round(plot.areaWidth))
        if (!next.unchanged) { trace = next; plot.requestPaint() }
    }
    Timer { interval: 250; repeat: true; running: chart.visible; onTriggered: chart.refresh() }
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 18; spacing: 12
        RowLayout {
            Layout.fillWidth: true
            Text { text: chart.names[chart.channel] + " (" + chart.unit + ")"; color: "#eef5f6"; font.pixelSize: 23; font.bold: true }
            Text {
                Layout.fillWidth: true; horizontalAlignment: Text.AlignRight; elide: Text.ElideMiddle
                text: chart.viewer.replay ? decodeURIComponent(chart.viewer.replayFile.toString().split("/").pop()) :
                      "实时" + (chart.viewer.shownVehicle ? "  ·  飞机 " + chart.viewer.shownVehicle : "")
                color: "#a8bdc7"; font.pixelSize: 13
            }
        }
        RowLayout {
            spacing: 6
            Repeater {
                model: chart.names
                Button {
                    id: tab
                    required property string modelData
                    required property int index
                    text: modelData
                    implicitWidth: 76; implicitHeight: 32
                    onClicked: { chart.channel = index; chart.cursor = ({}); chart.refresh() }
                    contentItem: Text {
                        text: tab.text; horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter
                        color: tab.index === chart.channel ? "#a4f0dd" : "#c6d8de"; font.pixelSize: 13
                    }
                    background: Rectangle {
                        radius: 4; color: tab.index === chart.channel ? "#244d49" : "#1c2e38"
                        border.color: tab.index === chart.channel ? "#579d8a" : "#3d525d"
                    }
                }
            }
        }
        Rectangle {
            Layout.fillWidth: true; Layout.fillHeight: true
            color: "#14232d"; radius: 5; border.color: "#354b58"
            Canvas {
                id: plot; objectName: "historyPlot"; anchors.fill: parent
                Accessible.role: Accessible.Graphic
                Accessible.name: chart.names[chart.channel] + "变化曲线"
                Accessible.description: chart.trace.count ? summary.text : chart.trace.status
                readonly property real x0: 67
                readonly property real y0: 18
                readonly property real areaWidth: Math.max(1, width - x0 - 23)
                readonly property real areaHeight: Math.max(1, height - y0 - 45)
                onWidthChanged: if (chart.visible) Qt.callLater(chart.refresh)
                onHeightChanged: requestPaint()
                onPaint: {
                    const ctx = getContext("2d")
                    ctx.clearRect(0, 0, width, height)
                    const d = chart.trace
                    if (!d.count) return
                    const pad = Math.max(0.5, (d.maximum - d.minimum) * 0.06)
                    const low = d.minimum - pad, high = d.maximum + pad
                    const end = Math.max(d.duration, 0.01)
                    const xp = t => x0 + t / end * areaWidth
                    const yp = v => y0 + (high - v) / (high - low) * areaHeight
                    ctx.font = "12px sans-serif"
                    ctx.lineWidth = 1; ctx.strokeStyle = "#344954"; ctx.fillStyle = "#a7bac4"
                    ctx.beginPath()
                    for (let i = 0; i <= 4; ++i) {
                        const x = x0 + i * areaWidth / 4, y = y0 + i * areaHeight / 4
                        ctx.moveTo(x, y0); ctx.lineTo(x, y0 + areaHeight)
                        ctx.moveTo(x0, y); ctx.lineTo(x0 + areaWidth, y)
                        ctx.textAlign = "right"
                        ctx.fillText((high - (high-low)*i/4).toFixed(high-low < 20 ? 1 : 0), x0-8, y+4)
                        ctx.textAlign = "center"
                        ctx.fillText((end*i/4).toFixed(end < 4 ? 2 : end < 40 ? 1 : 0), x, y0+areaHeight+17)
                    }
                    ctx.stroke()
                    ctx.fillText("时间 (s)", x0 + areaWidth/2, height-6)
                    ctx.strokeStyle = "#6de2c2"; ctx.fillStyle = "#6de2c2"; ctx.lineWidth = 1.7
                    ctx.beginPath()
                    for (const line of d.lines) {
                        ctx.moveTo(xp(line[0]), yp(line[1]))
                        if (line.length === 2) ctx.fillRect(xp(line[0])-1.5, yp(line[1])-1.5, 3, 3)
                        for (let j = 2; j < line.length; j += 2) ctx.lineTo(xp(line[j]), yp(line[j+1]))
                    }
                    ctx.stroke()
                    const c = chart.cursor
                    if (c.t !== undefined) {
                        ctx.strokeStyle = "#f3b77c"; ctx.fillStyle = "#f3b77c"; ctx.lineWidth = 1
                        ctx.beginPath(); ctx.moveTo(xp(c.t), y0); ctx.lineTo(xp(c.t), y0+areaHeight); ctx.stroke()
                        ctx.beginPath(); ctx.arc(xp(c.t), yp(c.y), 3.5, 0, 2*Math.PI); ctx.fill()
                    }
                }
                MouseArea {
                    anchors.fill: parent; hoverEnabled: true
                    onPositionChanged: mouse => {
                        const frac = (mouse.x - plot.x0) / plot.areaWidth
                        chart.cursor = chart.trace.count && frac >= 0 && frac <= 1 ?
                            chart.viewer.historyProvider.nearest(chart.channel, frac * chart.trace.duration) : ({})
                        plot.requestPaint()
                    }
                    onExited: { chart.cursor = ({}); plot.requestPaint() }
                }
            }
            Text {
                anchors.centerIn: parent; visible: !chart.trace.count
                text: chart.trace.status || "等待测量数据"; color: "#b6c9d3"; font.pixelSize: 15
            }
        }
        Text {
            id: summary
            Layout.fillWidth: true
            Accessible.role: Accessible.StaticText
            Accessible.name: text
            color: "#b9cdd4"; font.pixelSize: 13
            text: chart.cursor.t !== undefined ?
                  chart.cursor.t.toFixed(3) + " s     " + chart.cursor.y.toFixed(2) + " " + chart.unit :
                  chart.trace.count ? "时长 " + chart.trace.duration.toFixed(1) + " s     最小 " +
                    chart.trace.minimum.toFixed(2) + " " + chart.unit + "     最大 " +
                    chart.trace.maximum.toFixed(2) + " " + chart.unit : " "
        }
    }
}
