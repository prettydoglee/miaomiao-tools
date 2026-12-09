import QtQuick
import QGroundControl.ModelReplay 1.0

QtObject {
    id: playback
    objectName: "logPlayback"
    required property var window
    property var active: null
    property var pending: null
    property bool ended: false
    property int vehicleId: 0
    property string modeText: ""
    property string armText: ""
    property double statusTime: 0
    property bool seekable: false
    property bool playing: false
    property double duration: 0
    property double position: 0
    property double epochMs: 0
    property double startedAt: 0
    property var seekTarget: null
    property int revision: 0
    property bool waiting: false
    property bool hasFrame: false
    property string ghostKey: ""
    readonly property Timer ticker: Timer {
        interval: 25; repeat: true; running: playback.seekable && playback.playing
        onTriggered: playback.requestNext()
    }
    readonly property string fileName: active ? active.fileName : ""
    signal errorMessage(string detail)

    function requestNext() {
        if (!active || !seekable || waiting) return
        let target = seekTarget
        if (target === null) {
            if (!playing) return
            target = Math.min(duration, active.clock() - startedAt)
            if (target <= position) return
        }
        waiting = true
        const previous = hasFrame ? position : -1
        if (window.showGhosts && window.showPosition) {
            const key = previous < 0 || target < previous ? "" : ghostKey
            active.requestGhostFrame(revision, previous, target, window.ghostIntervalMs, window.ghostCount, key)
        } else {
            active.requestFrame(revision, previous, target)
        }
    }
    function refreshGhosts() {
        ghostKey = ""
        window.ghostFrames = []
        if (seekable && active) seek(seekTarget ?? position)
    }
    function seek(seconds) {
        if (!seekable || !Number.isFinite(seconds)) return
        ++revision
        seekTarget = Math.max(0, Math.min(duration, seconds))
        requestNext()
    }
    function setPlaying(run) {
        if (!seekable || !duration) return
        if (run && ended && seekTarget === null) seek(0)
        if (!run && waiting && seekTarget === null) ++revision
        playing = run
        startedAt = active.clock() - position
    }
    function restart() {
        if (seekable) { seek(0); setPlaying(true) }
        else if (active) open(active.fileUrl)
    }
    function resetFrame() {
        modeText = armText = ""
        statusTime = 0
        window.resetModel()
    }
    function applyEvent(event, now, indexed) {
        if (indexed) window.clockMs = now
        if (event[0] === "pose") {
            window.applyAttitude(event[1], event[2], event[3], event[4],
                                 event[5] ?? NaN, event[6] ?? NaN, event[7] ?? NaN, event[8], 0, indexed)
        } else if (event[0] === "position") {
            window.applyPosition(event[1] ?? NaN, event[2] ?? NaN, event[3] ?? NaN, event[4], event[5] ?? 0)
        } else if (event[0] === "reference") {
            window.applyReference(event[1] ?? NaN, event[2] ?? NaN, event[3] ?? NaN, event[4], event[5])
        } else if (event[0] === "mode") {
            modeText = event[1]
            armText = event[2]
            statusTime = now
        }
    }
    function receiveFrame(event) {
        waiting = false
        if (event[1] !== revision) { requestNext(); return }
        const rows = event[4]
        window.batchingTrails = rows.length > 32
        try {
            if (event[3]) resetFrame()
            for (const row of rows) applyEvent(row[1], epochMs + row[0] * 1000, true)
        } finally {
            window.batchingTrails = false
        }
        hasFrame = true
        if (event.length > 5) {
            ghostKey = event[5]
            if (event[6] !== null) window.ghostFrames = event[6]
        }
        position = event[2]
        window.clockMs = epochMs + position * 1000
        if (seekTarget !== null) {
            seekTarget = null
            startedAt = active.clock() - position
        }
        ended = position >= duration
        if (ended) playing = false
    }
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
        seekable = playing = waiting = hasFrame = false
        seekTarget = null
        ghostKey = ""
        duration = position = 0
        active = null
        pending = null
        dispose(candidate)
        dispose(old)
        ended = false
        resetFrame()
    }
    function fail(reader, detail) {
        if (reader === pending) {
            pending = null
            dispose(reader)
        } else if (reader === active && (seekable || !ended)) {
            seekable = playing = waiting = false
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
            waiting = hasFrame = false
            duration = event[2] ?? 0
            position = 0
            epochMs = Date.now()
            ghostKey = ""
            seekable = event.length > 2
            playing = seekable && duration > 0
            seekTarget = null
            resetFrame()
            if (seekable) seek(0)
        } else if (reader === active) {
            if (event[0] === "frame") {
                receiveFrame(event)
            } else if (event[0] === "end") {
                window.clockMs = Date.now()
                ended = true
            } else {
                applyEvent(event, Date.now(), false)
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
