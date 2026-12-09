import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Basic as Basic
import QtQuick.Layouts
import QtQuick.Window
import QtQuick.Dialogs
import QtCore

Window {
    id: win
    title: "轨迹姿态3D回放"
    width: 1000
    height: 710
    minimumWidth: 660
    minimumHeight: 520
    color: "#101a22"

    property int vehicleId: 0
    property string modeText: ""
    property string armText: ""
    property string inputName: ""
    property string inputIssue: ""
    property bool captureEnabled: false
    property url flightDirectory
    property url lastFlightUrl
    property string flightStatus: ""
    property string liveRates: ""
    property bool canConnectReference: false
    property string referenceLinkStatus: ""
    signal referenceLinkRequested(bool enabled)
    property int liveAttitudeBlendMs: 0
    property int livePositionBlendMs: 0
    property int requestedSystem: 0
    property var historyProvider: null
    readonly property bool replay: !!playback.active
    readonly property url replayFile: replay ? playback.active.fileUrl : ""
    readonly property bool replayEnded: playback.ended
    readonly property bool recordedStatus: playback.statusTime > 0 && (playback.fileName.toLowerCase().endsWith(".ulg") ||
                                            clockMs - playback.statusTime <= 4000)
    readonly property int shownVehicle: replay ? playback.vehicleId : vehicleId
    readonly property string shownMode: replay ? (recordedStatus ? playback.modeText : "") : modeText
    readonly property string shownArm: replay ? (recordedStatus ? playback.armText : "") : armText
    signal liveRequested()
    function openReplay(url) { playback.open(url) }
    function returnToLive() { playback.clear(); liveRequested() }
    onClosing: { curves.close(); playback.clear() }
    onReplayFileChanged: if (curves.visible) Qt.callLater(curves.selectSource)
    onShownVehicleChanged: if (curves.visible) Qt.callLater(curves.selectSource)
    HistoryWindow { id: curves; viewer: win }
    ModelLogPlayback {
        id: playback
        window: win
        onWaitingChanged: if (!waiting && win.exportTarget) Qt.callLater(win.finishSceneExport)
        onErrorMessage: (detail) => { logError.informativeText = detail; logError.open() }
    }
    FileDialog {
        id: logPicker
        objectName: "logPicker"
        title: "选择日志回放"
        nameFilters: ["飞行日志 (*.tlog *.bag *.ulg)", "QGC 遥测日志 (*.tlog)", "鲁班猫 ROS bag (*.bag)", "X7 飞控日志 (*.ulg)"]
        onAccepted: win.openReplay(selectedFile)
    }
    MessageDialog { id: logError; title: "日志回放"; text: "无法回放这个文件" }
    SceneOptions { id: sceneOptions; objectName: "sceneOptions"; viewer: win }
    FileDialog {
        id: imagePicker
        title: "导出当前三维视图"
        fileMode: FileDialog.SaveFile
        nameFilters: ["PNG 图像 (*.png)"]
        defaultSuffix: "png"
        onAccepted: win.saveScenePng(selectedFile)
    }
    property var exportTarget: null
    property string imageStatus: ""
    function saveScenePng(url) {
        playback.setPlaying(false)
        exportTarget = url
        finishSceneExport()
    }
    function finishSceneExport() {
        if (!exportTarget || (playback.seekable && (playback.waiting || playback.seekTarget !== null))) return
        const url = exportTarget
        exportTarget = null
        modelScene.exportPng(url)
    }
    Timer { id: statusTimer; interval: 5000; onTriggered: win.imageStatus = "" }
    MessageDialog { id: imageError; title: "导出三维图"; text: "PNG 保存失败，请检查保存位置后重试。" }
    property double lastSample: 0
    property double lastQuaternion: 0
    property double clockMs: 0
    function sampleClock() { return playback.seekable ? clockMs : Date.now() }
    property bool quaternionSource: false
    property real roll: NaN
    property real pitch: NaN
    property real heading: NaN
    property var bodyRates: [NaN, NaN, NaN]
    readonly property bool fresh: lastSample > 0 && clockMs - lastSample <= 2000 && !replayEnded && (replay || !inputIssue.length)
    readonly property color accent: fresh ? (replay ? "#a5befb" : "#6bdbc0") : "#efb879"
    readonly property string stateText: !replay && inputIssue.length ? inputIssue : replayEnded ? "回放结束" :
        playback.seekable && !playback.playing ? "回放已暂停" : !lastSample ? "等待姿态" :
        !fresh ? "姿态中断 · 画面冻结" : replay ? "日志回放" : "姿态更新中"
    property quaternion sceneRotation: Qt.quaternion(1, 0, 0, 0)

    Settings {
        id: features
        category: "ShengtaiModel"
        property bool showPosition: true
        property bool showTrail: true
        property bool showReference: false
        property real groundHeight: 0
        property bool showMounts: false
        property bool showGhosts: false
        property int ghostIntervalMs: 500
        property int ghostCount: 8
    }
    property alias showPosition: features.showPosition
    property alias showTrail: features.showTrail
    property alias showReference: features.showReference
    property alias groundHeight: features.groundHeight
    property alias showMounts: features.showMounts
    property alias showGhosts: features.showGhosts
    property alias ghostIntervalMs: features.ghostIntervalMs
    property alias ghostCount: features.ghostCount
    property var ghostFrames: []
    function scheduleGhostRefresh() {
        if (playback && playback.seekable) Qt.callLater(playback.refreshGhosts)
    }
    onShowPositionChanged: scheduleGhostRefresh()
    onShowGhostsChanged: scheduleGhostRefresh()
    onGhostIntervalMsChanged: scheduleGhostRefresh()
    onGhostCountChanged: scheduleGhostRefresh()
    property string referenceSource: ""
    property string referenceSegment: ""
    property double referenceTime: 0
    property var pendingReference: null
    function resetReference() {
        referenceSource = referenceSegment = ""
        referenceTime = 0
        pendingReference = null
        modelScene.clearReference()
    }
    function applyReference(north, east, down, source, segment) {
        const now = sampleClock()
        if (![north, east, down].every(Number.isFinite)) {
            if (referenceTime) modelScene.breakReference()
            pendingReference = null
            referenceTime = 0
            return
        }
        if (referenceSource.length && source !== referenceSource) resetReference()
        if (segment !== referenceSegment || (referenceTime && now - referenceTime > 2000)) modelScene.breakReference()
        referenceTime = now
        referenceSource = source
        referenceSegment = segment
        const point = Qt.vector3d(north, east, -down)
        if (positionOrigin !== null) modelScene.addReference(point.minus(positionOrigin))
        else pendingReference = point
    }
    property var positionOrigin: null
    property bool positionRebasePending: false
    property vector3d localNeu: Qt.vector3d(0, 0, 0)
    property vector3d offsetNeu: Qt.vector3d(0, 0, 0)
    property double positionTime: 0
    property bool positionValid: false
    property bool batchingTrails: false
    readonly property bool positionFresh: positionValid && (replay || !inputIssue.length) && clockMs - positionTime <= 2000
    readonly property string positionStatus: !positionTime ? "等待位置数据" :
        !positionValid ? "定位无效" : !positionFresh ? "位置中断" : ""

    function resetModel() {
        ghostFrames = []
        liveAttitudeBlendMs = livePositionBlendMs = 0
        lastSample = 0
        lastQuaternion = 0
        sceneRotation = Qt.quaternion(1, 0, 0, 0)
        roll = pitch = heading = NaN
        bodyRates = [NaN, NaN, NaN]
        positionOrigin = null
        positionRebasePending = false
        localNeu = Qt.vector3d(0, 0, 0)
        offsetNeu = Qt.vector3d(0, 0, 0)
        positionTime = 0
        positionValid = false
        resetReference()
        modelScene.clearTrail()
    }
    function pushPosition(north, east, down) {
        if (!replay) applyPosition(north, east, down, false, 0)
    }
    function breakLiveTrail() { if (!replay) modelScene.breakTrail() }
    function breakLiveReference() {
        if (!replay && referenceTime) { modelScene.breakReference(); pendingReference = null; referenceTime = 0 }
    }
    function applyPosition(north, east, down, resetOrigin, ageMs = 0) {
        if (resetOrigin) positionRebasePending = true
        clockMs = sampleClock()
        const sampleTime = clockMs - ageMs
        if (positionTime && sampleTime - positionTime > 2000) modelScene.breakTrail()
        positionTime = sampleTime
        positionValid = Number.isFinite(north) && Number.isFinite(east) && Number.isFinite(down)
        if (!positionValid) {
            modelScene.breakTrail()
            return
        }
        // Both live telemetry and log replay supply NED. The viewer displays height up.
        const sample = Qt.vector3d(north, east, -down)
        localNeu = sample
        if (positionOrigin === null || positionRebasePending) {
            if (positionRebasePending) resetReference()
            modelScene.clearTrail()
            positionOrigin = sample
            positionRebasePending = false
            if (pendingReference !== null && clockMs - referenceTime <= 2000)
                modelScene.addReference(pendingReference.minus(positionOrigin))
            pendingReference = null
        }
        offsetNeu = sample.minus(positionOrigin)
        modelScene.addTrailPoint(offsetNeu)
    }
    function pushAttitude(w, x, y, z, p, q, r, fromQuaternion) {
        if (!replay) applyAttitude(w, x, y, z, p, q, r, fromQuaternion)
    }
    function applyAttitude(w, x, y, z, p, q, r, fromQuaternion, ageMs = 0, sourceSelected = false) {
        const now = sampleClock()
        const sampleTime = now - ageMs
        const norm = Math.hypot(w, x, y, z)
        if (!isFinite(norm) || norm < 0.5 || norm > 1.5) return
        if (!sourceSelected && !fromQuaternion && lastQuaternion > 0 && sampleTime - lastQuaternion < 50) return
        if (fromQuaternion) lastQuaternion = sampleTime
        w /= norm; x /= norm; y /= norm; z /= norm
        // Body FRD and world NED are both mapped to Qt (east, up, south).
        sceneRotation = modelScene.bodyRotation(w, x, y, z)
        const sinPitch = Math.max(-1, Math.min(1, 2 * (w*y - z*x)))
        const deg = 180 / Math.PI
        pitch = Math.asin(sinPitch) * deg
        const vertical = Math.abs(sinPitch) > 0.99995
        roll = vertical ? NaN : Math.atan2(2*(w*x + y*z), 1-2*(x*x + y*y)) * deg
        const yaw = Math.atan2(2*(w*z + x*y), 1-2*(y*y + z*z)) * deg
        heading = vertical ? NaN : (yaw + 360) % 360
        bodyRates = [p * deg, q * deg, r * deg]
        quaternionSource = fromQuaternion
        lastSample = sampleTime
        clockMs = now
    }
    function number(value, angle) {
        if ((!win.fresh && !win.replayEnded) || !isFinite(value)) return "—"
        const rounded = Math.round(value * 10) / 10
        return (angle && rounded === 360 ? 0 : rounded).toFixed(1)
    }
    Timer { interval: 200; repeat: true; running: win.visible && !playback.seekable && !win.replayEnded; onTriggered: win.clockMs = Date.now() }

    function formatTime(seconds) {
        const tenths = Math.floor(Math.max(0, seconds) * 10)
        const minutes = Math.floor(tenths / 600)
        const pad = n => String(n).padStart(2, "0")
        const prefix = minutes >= 60 ? Math.floor(minutes / 60) + ":" + pad(minutes % 60) : pad(minutes)
        return prefix + ":" + pad(Math.floor(tenths / 10) % 60) + "." + (tenths % 10)
    }

    component Caption: Text { color: "#a0b6c0"; font.pixelSize: 13 }
    component MetricButton: AbstractButton {
        id: metric
        required property int channel
        required property string titleText
        required property string valueText
        property bool angle: channel < 3
        objectName: "metric" + channel
        width: parent.width
        implicitHeight: angle ? 57 : 27
        enabled: !!win.historyProvider
        Accessible.name: titleText + "变化曲线"
        hoverEnabled: true
        onClicked: curves.openMetric(channel)
        ToolTip.visible: hovered; ToolTip.delay: 450; ToolTip.text: "查看" + titleText + "整段曲线"
        background: Rectangle { radius: 4; color: metric.hovered || metric.activeFocus ? "#233944" : "transparent" }
        contentItem: Column {
            leftPadding: 5
            Text {
                visible: metric.angle; text: metric.titleText + " (°)" + (metric.enabled ? "  ↗" : "")
                color: "#a0b6c0"; font.pixelSize: 13
            }
            Text {
                text: metric.angle ? metric.valueText : metric.titleText + "   " + metric.valueText + " °/s" + (metric.enabled ? "  ↗" : "")
                color: metric.angle ? "#f0f6f7" : "#a0c9c1"; font.pixelSize: metric.angle ? 30 : 14
            }
        }
    }
    component ViewButton: Button {
        id: viewButton
        implicitHeight: 32
        implicitWidth: 55
        contentItem: Text {
            text: viewButton.text; horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter
            color: viewButton.enabled ? "#d7e4e8" : "#71828a"; font.pixelSize: 13
        }
        background: Rectangle {
            color: viewButton.down ? "#39525f" : (viewButton.hovered ? "#2c424d" : "#1d303b")
            radius: 4; border.color: "#435964"
        }
    }
    ColumnLayout {
        anchors.fill: parent
        spacing: 0
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: 78
            color: "#101a22"
            RowLayout {
                anchors.fill: parent
                anchors.margins: 18
                spacing: 18
                ColumnLayout {
                    spacing: 2
                    Layout.fillWidth: true
                    Layout.minimumWidth: 0
                    Text { text: "轨迹姿态3D回放"; color: "#f1f5f6"; font.pixelSize: 24; font.bold: true }
                    Caption {
                        Layout.fillWidth: true; elide: Text.ElideMiddle
                        text: (win.replay ? "日志回放  ·  " + playback.fileName : win.inputName) +
                              (win.shownVehicle ? "  /  飞机 " + win.shownVehicle : "")
                    }
                }
                Text { text: [win.shownMode, win.shownArm].filter(v => v.length).join("  ·  "); color: "#d3e0e5"; font.pixelSize: 15 }
                RowLayout {
                    spacing: 7
                    Rectangle { width: 8; height: 8; radius: 4; color: win.accent }
                    Text { text: win.stateText; color: win.accent; font.pixelSize: 14; font.bold: true }
                }
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Layout.leftMargin: 18; Layout.rightMargin: 18; Layout.bottomMargin: 10
            spacing: 8
            ViewButton { objectName: "pickLog"; text: "选择日志回放"; implicitWidth: 106; onClicked: logPicker.open() }
            ViewButton {
                objectName: "replayLastFlight"; text: "回放最近航段"; implicitWidth: 108
                visible: win.captureEnabled
                enabled: win.lastFlightUrl.toString().length > 0
                onClicked: win.openReplay(win.lastFlightUrl)
            }
            ViewButton { objectName: "restartLog"; text: "重新播放"; implicitWidth: 78; visible: win.replay; onClicked: playback.restart() }
            ViewButton { text: "返回实时"; implicitWidth: 78; visible: win.replay || !!playback.pending; onClicked: win.returnToLive() }
            Caption {
                Layout.fillWidth: true; Layout.minimumWidth: 0; elide: Text.ElideRight
                text: win.imageStatus || (playback.pending ? "正在读取  " + playback.pending.fileName : win.flightStatus)
                ToolTip.visible: statusHover.hovered && truncated
                ToolTip.text: text
                HoverHandler { id: statusHover }
            }
            ViewButton {
                objectName: "featuresButton"
                text: "功能 ▾"; implicitWidth: 70
                onClicked: featureMenu.open()
                Menu {
                    id: featureMenu
                    y: parent.height
                    width: 214
                    MenuItem {
                        text: "选择已存航段…"
                        visible: win.captureEnabled
                        height: visible ? implicitHeight : 0
                        onTriggered: { logPicker.currentFolder = win.flightDirectory; logPicker.open() }
                    }
                    MenuItem {
                        objectName: "showPositionItem"
                        text: "显示 XYZ 位置"
                        checkable: true
                        checked: win.showPosition
                        onTriggered: win.showPosition = checked
                    }
                    MenuItem {
                        objectName: "showTrailItem"
                        text: "显示实测航迹"
                        enabled: win.showPosition
                        checkable: true
                        checked: win.showTrail
                        onTriggered: win.showTrail = checked
                    }
                    MenuItem {
                        objectName: "showReferenceItem"
                        text: "显示参考轨迹"
                        enabled: win.showPosition
                        checkable: true
                        checked: win.showReference
                        onTriggered: win.showReference = checked
                    }
                    MenuItem {
                        visible: win.canConnectReference && !win.replay
                        height: visible ? implicitHeight : 0
                        text: "从鲁班猫读取 MPC 参考"
                        checkable: true
                        onTriggered: {
                            if (checked) { win.showPosition = true; win.showReference = true }
                            win.referenceLinkRequested(checked)
                        }
                    }
                    MenuSeparator {}
                    MenuItem {
                        objectName: "showMountsItem"; text: "显示重心与 IMU"
                        checkable: true; checked: win.showMounts
                        onTriggered: win.showMounts = checked
                    }
                    MenuItem {
                        objectName: "groundOptionsItem"; text: "地面 Z 高度…"
                        onTriggered: sceneOptions.editGround()
                    }
                    MenuItem {
                        objectName: "ghostOptionsItem"; text: "轨迹重影…"
                        enabled: playback.seekable
                        onTriggered: sceneOptions.editGhosts()
                    }
                    MenuItem {
                        objectName: "exportSceneItem"; text: "导出三维图 PNG…"
                        enabled: !modelScene.exporting && !win.exportTarget
                        onTriggered: { playback.setPlaying(false); imagePicker.open() }
                    }
                }
            }
        }
        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true
            clip: true
            color: "#14212a"
            AircraftScene {
                id: modelScene
                objectName: "aircraftScene"
                anchors.fill: parent
                orientation: win.sceneRotation
                attitudeBlendMs: win.replay ? 0 : win.liveAttitudeBlendMs
                positionBlendMs: win.replay ? 0 : win.livePositionBlendMs
                positionActive: win.showPosition && win.positionOrigin !== null
                originHeight: win.positionOrigin === null ? 0 : win.positionOrigin.z
                measuredHeight: win.positionOrigin !== null ? win.localNeu.z : NaN
                groundHeight: win.groundHeight
                originNeu: win.positionOrigin ?? Qt.vector3d(0, 0, 0)
                showMounts: win.showMounts
                ghostFrames: win.replay && win.showGhosts && win.showPosition ? win.ghostFrames : []
                onImageExported: (success) => {
                    if (success) { win.imageStatus = "三维图已保存"; statusTimer.restart() }
                    else imageError.open()
                }
                showTrail: win.showTrail
                showReference: win.showReference
                batchingTrails: win.batchingTrails
            }
            Row {
                anchors { left: parent.left; top: parent.top; margins: 18 }
                spacing: 7
                Rectangle { width: 11; height: 4; radius: 2; color: "#efa365"; anchors.verticalCenter: parent.verticalCenter }
                Caption { text: "前翼" }
                Rectangle {
                    visible: modelScene.positionActive && win.showTrail
                    width: 14; height: 3; radius: 1; color: "#52e5bb"; anchors.verticalCenter: parent.verticalCenter
                }
                Caption { visible: modelScene.positionActive && win.showTrail; text: "实测航迹" }
                Caption { visible: playback.seekable && win.showGhosts && win.showPosition; text: "历史机影 " + win.ghostFrames.length }
                Rectangle {
                    visible: win.showPosition && win.showReference
                    width: 14; height: 3; radius: 1; color: "#dca8ff"; anchors.verticalCenter: parent.verticalCenter
                }
                Caption {
                    visible: win.showPosition && win.showReference
                    Accessible.role: Accessible.StaticText
                    Accessible.name: text
                    text: (win.referenceSource.length ? win.referenceSource :
                          (win.replayEnded ? "无参考位置" : "等待参考位置")) +
                          (!win.replay && win.referenceLinkStatus.length ? " · " + win.referenceLinkStatus : "")
                }
            }
            Row {
                anchors { right: parent.right; top: parent.top; margins: 14 }
                spacing: 5
                ViewButton {
                    objectName: "trailOverview"
                    visible: modelScene.positionActive && (win.showTrail || (win.showReference && modelScene.referenceExtent))
                    text: modelScene.overview ? "跟随飞机" : "航迹全览"
                    implicitWidth: 80
                    onClicked: modelScene.overview = !modelScene.overview
                }
                ViewButton { text: "斜视"; onClicked: modelScene.setView(138, 26) }
                ViewButton { text: "俯视"; onClicked: modelScene.setView(0, 90) }
                ViewButton { text: "侧视"; onClicked: modelScene.setView(90, 0) }
            }
            Caption {
                id: sourceCaption
                anchors { left: parent.left; right: navigationHint.left; bottom: parent.bottom; margins: 16 }
                elide: Text.ElideRight
                text: (!win.lastSample ? (win.shownMode.length ? "已收到心跳 · 等待飞控姿态" : "模型预览 · 尚未收到飞控姿态") :
                      (win.fresh && !isFinite(win.heading) ? "机头接近垂直 · 滚转与航向无法独立读出" :
                      (win.replay && playback.fileName.toLowerCase().endsWith(".ulg") ? "vehicle_attitude" :
                       win.quaternionSource ? "ATTITUDE_QUATERNION" : "ATTITUDE"))) +
                      (!win.replay && win.liveRates.length ? "  ·  " + win.liveRates : "")
            }
            Caption {
                visible: win.positionOrigin === null
                anchors { left: sourceCaption.left; bottom: sourceCaption.top; bottomMargin: 3 }
                Accessible.role: Accessible.StaticText
                Accessible.name: text
                text: "地面预览 · 等待局部位置"
            }
            Caption {
                id: navigationHint
                anchors { right: parent.right; bottom: parent.bottom; margins: 16 }
                Accessible.role: Accessible.StaticText
                Accessible.name: text
                text: "左键旋转  ·  中键平移  ·  滚轮缩放"
            }
        }
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: 46
            color: "#14242e"
            visible: playback.seekable
            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 18; anchors.rightMargin: 18
                spacing: 12
                ViewButton {
                    objectName: "playPause"
                    text: playback.playing ? "暂停" : playback.ended ? "重播" : "继续"
                    enabled: playback.duration > 0
                    onClicked: playback.setPlaying(!playback.playing)
                }
                Caption { text: "回放进度" }
                Basic.Slider {
                    id: timeline
                    objectName: "replaySlider"
                    Accessible.name: "回放进度"
                    Layout.fillWidth: true
                    implicitHeight: 34
                    leftPadding: 8; rightPadding: 8
                    from: 0; to: playback.duration
                    enabled: playback.duration > 0
                    property bool resumeOnRelease: false
                    property var dragReader: null
                    onPressedChanged: {
                        if (pressed) {
                            dragReader = playback.active
                            resumeOnRelease = playback.playing
                            playback.setPlaying(false)
                        } else if (dragReader !== null) {
                            if (dragReader === playback.active) {
                                playback.seek(value)
                                if (resumeOnRelease && value < to) playback.setPlaying(true)
                            }
                            dragReader = null
                        }
                    }
                    onMoved: if (!pressed && dragReader === null) playback.seek(value)
                    Keys.onPressed: (event) => {
                        switch (event.key) {
                        case Qt.Key_Left:  playback.seek(value - 1); break
                        case Qt.Key_Right: playback.seek(value + 1); break
                        case Qt.Key_Home:  playback.seek(0); break
                        case Qt.Key_End:   playback.seek(to); break
                        default: return
                        }
                        event.accepted = true
                    }
                    Connections {
                        target: playback
                        function onPositionChanged() {
                            if (!timeline.pressed) timeline.value = playback.position
                        }
                    }
                    background: Rectangle {
                        x: timeline.leftPadding; y: (timeline.height - height) / 2
                        width: timeline.availableWidth; height: 5; radius: 2.5
                        color: "#415664"
                        Rectangle { width: parent.width * timeline.visualPosition; height: parent.height; radius: parent.radius; color: "#76cfcc" }
                    }
                    handle: Rectangle {
                        x: timeline.leftPadding + timeline.visualPosition * (timeline.availableWidth - width)
                        y: (timeline.height - height) / 2
                        implicitWidth: 16; implicitHeight: 16; radius: 8
                        color: timeline.pressed || timeline.activeFocus ? "#e8fffc" : "#9be1dc"
                        border.color: "#234750"
                    }
                }
                Text {
                    objectName: "replayTime"
                    text: win.formatTime(timeline.pressed ? timeline.value : playback.position) + " / " + win.formatTime(playback.duration)
                    color: "#e3efef"; font.pixelSize: 14; font.family: "Consolas"
                    Accessible.role: Accessible.StaticText
                    Accessible.name: text
                }
            }
        }
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: 42
            color: "#192b35"
            visible: win.showPosition
            objectName: "positionReadout"
            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 20; anchors.rightMargin: 20
                spacing: 12
                Caption { text: "局部位置 (m)" }
                Repeater {
                    model: ["X 北", "Y 东", "Z 上"]
                    Text {
                        required property int index
                        required property string modelData
                        Layout.fillWidth: true
                        color: "#e3efef"; font.pixelSize: 15
                        text: modelData + "  " + (win.positionFresh ?
                              [win.localNeu.x, win.localNeu.y, win.localNeu.z][index].toFixed(2) : "—")
                    }
                }
                Caption {
                    text: win.positionStatus || ("地面 Z " + win.groundHeight.toFixed(2) + " m · 每格 0.5 m")
                    color: win.positionStatus ? "#efb879" : "#a0b6c0"
                }
            }
        }
        Row {
            id: metrics
            Layout.fillWidth: true
            Layout.margins: 20
            spacing: 16
            Repeater {
                model: ["滚转", "俯仰", "航向"]
                Column {
                    required property int index
                    required property string modelData
                    width: (metrics.width - 2 * metrics.spacing) / 3
                    spacing: 2
                    MetricButton { channel: index; titleText: modelData; valueText: win.number([win.roll, win.pitch, win.heading][index], index === 2) }
                    MetricButton { channel: index+3; titleText: ["机体 p", "机体 q", "机体 r"][index]; valueText: win.number(win.bodyRates[index], false) }
                }
            }
        }
    }
}
