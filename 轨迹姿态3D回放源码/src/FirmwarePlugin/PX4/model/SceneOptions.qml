import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Dialog {
    id: options
    required property var viewer
    property bool editingGround: true
    parent: Overlay.overlay
    anchors.centerIn: parent
    modal: true
    width: 388
    padding: 18
    title: editingGround ? "地面 Z 高度" : "轨迹重影"
    function editGround() {
        editingGround = true
        ground.text = viewer.groundHeight.toFixed(2)
        open()
        ground.forceActiveFocus()
        ground.selectAll()
    }
    function editGhosts() {
        editingGround = false
        ghosts.checked = viewer.showGhosts
        interval.text = String(viewer.ghostIntervalMs / 1000)
        count.value = viewer.ghostCount
        open()
    }
    onAccepted: {
        if (editingGround) {
            viewer.groundHeight = Number(ground.text)
        } else {
            viewer.ghostIntervalMs = Math.round(Number(interval.text) * 1000)
            viewer.ghostCount = count.value
            if (ghosts.checked) viewer.showPosition = true
            viewer.showGhosts = ghosts.checked
        }
    }
    contentItem: ColumnLayout {
        spacing: 10
        Label {
            Layout.fillWidth: true; wrapMode: Text.WordWrap
            text: options.editingGround ? "沿局部 Z 轴移动地面。正值升高，负值降低。" : "按固定时间间隔，把飞机当时的位置和姿态叠在航迹上。越近的机影越清晰。"
        }
        RowLayout {
            visible: options.editingGround
            Label { text: "地面 Z (m)" }
            TextField {
                id: ground; objectName: "groundHeightInput"
                Layout.fillWidth: true; selectByMouse: true
                validator: DoubleValidator { decimals: 2; notation: DoubleValidator.StandardNotation; locale: "C" }
                onAccepted: if (acceptableInput) options.accept()
            }
            Button { text: "恢复 0"; onClicked: ground.text = "0.00" }
        }
        Label {
            visible: options.editingGround
            Layout.fillWidth: true; wrapMode: Text.WordWrap
            text: options.viewer.positionOrigin === null ? "等待局部位置，当前地面仅供预览。" :
                  "当前重心 Z  " + options.viewer.localNeu.z.toFixed(2) + " m" +
                  (ground.acceptableInput ? "     重心距参考面  " + (options.viewer.localNeu.z - Number(ground.text)).toFixed(2) + " m" : "")
        }
        CheckBox { id: ghosts; objectName: "enableGhosts"; visible: !options.editingGround; text: "显示历史机影和 XYZ 位置" }
        GridLayout {
            visible: !options.editingGround
            columns: 2
            Label { text: "采样间隔 (s)" }
            TextField {
                id: interval; objectName: "ghostIntervalInput"
                Layout.fillWidth: true; selectByMouse: true
                validator: DoubleValidator { bottom: 0.05; top: 3600; decimals: 3; notation: DoubleValidator.StandardNotation; locale: "C" }
            }
            Label { text: "最多显示机影数" }
            SpinBox { id: count; objectName: "ghostCountInput"; from: 1; to: 24 }
        }
        Label {
            visible: !options.editingGround
            Layout.fillWidth: true; wrapMode: Text.WordWrap
            text: interval.acceptableInput ? "向前查看约 " + Number((Number(interval.text) * count.value).toFixed(2)) + " 秒，缺少位置或姿态的时刻留空。" : "采样间隔可设为 0.05 到 3600 秒。"
        }
    }
    footer: DialogButtonBox {
        Button {
            text: "应用"; objectName: "applySceneOptions"
            enabled: options.editingGround ? ground.acceptableInput && Number.isFinite(Number(ground.text)) : interval.acceptableInput
            DialogButtonBox.buttonRole: DialogButtonBox.AcceptRole
        }
        Button { text: "取消"; DialogButtonBox.buttonRole: DialogButtonBox.RejectRole }
    }
}
