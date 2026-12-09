import QtQuick
import QGroundControl.ModelReplay 1.0

QtObject {
    id: playback
    required property var window
    property var active: null
    property var pending: null
    property bool ended: false
    property int vehicleId: 0
    property string modeText: ""
    property string armText: ""
    property double statusTime: 0
    readonly property string fileName: active ? active.fileName : ""
    signal errorMessage(string detail)

    function dispose(reader) {
        if (reader) {
            reader.stop()
            reader.destroy()
        }
    }
    function open(url) {
        const previous = pending
        pending = null
        dispose(previous)
        pending = factory.createObject(playback, {fileUrl: url})
        pending.start(url, window.requestedSystem)
    }
    function clear() {
        const old = active, candidate = pending
        active = null
        pending = null
        dispose(candidate)
        dispose(old)
        ended = false
        window.resetModel()
    }
    function fail(reader, detail) {
        if (reader === pending) {
            pending = null
            dispose(reader)
        } else if (reader === active && !ended) {
            ended = true
            reader.stop()
        } else {
            return
        }
        errorMessage(detail)
    }
    function receive(reader, event) {
        if (reader !== active && reader !== pending) return
        if (event[0] === "error") {
            fail(reader, event[1])
        } else if (event[0] === "open" && reader === pending) {
            const old = active
            active = reader
            pending = null
            dispose(old)
            ended = false
            vehicleId = event[1]
            modeText = armText = ""
            statusTime = 0
            window.resetModel()
        } else if (reader === active) {
            if (event[0] === "pose") {
                window.applyAttitude(event[1], event[2], event[3], event[4],
                                     event[5] ?? NaN, event[6] ?? NaN, event[7] ?? NaN, event[8])
            } else if (event[0] === "position") {
                window.applyPosition(event[1] ?? NaN, event[2] ?? NaN, event[3] ?? NaN, event[4], event[5] ?? 0)
            } else if (event[0] === "reference") {
                window.applyReference(event[1] ?? NaN, event[2] ?? NaN, event[3] ?? NaN, event[4], event[5])
            } else if (event[0] === "mode") {
                modeText = event[1]
                armText = event[2]
                statusTime = Date.now()
            } else if (event[0] === "end") {
                window.clockMs = Date.now()
                ended = true
            }
        }
    }
    property Component factory: Component {
        ModelLogReader {
            id: reader
            required property url fileUrl
            readonly property string fileName: decodeURIComponent(fileUrl.toString().split("/").pop())
            onLine: (line) => {
                try {
                    playback.receive(reader, JSON.parse(line))
                } catch (e) {
                    playback.fail(reader, e.toString())
                }
            }
            onFailed: (reason) => playback.fail(reader, reason)
            onFinished: playback.fail(reader, "日志读取意外结束。")
        }
    }
}
