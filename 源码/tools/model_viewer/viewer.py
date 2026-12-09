"""Show live aircraft attitude or replay a local flight log."""
import argparse
import base64
import os
from pathlib import Path
import re
import shlex
import socket
import sys
import time

from PySide6.QtCore import QProcess, QTimer, QUrl
from PySide6.QtGui import QIcon
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtWidgets import QApplication, QMessageBox
from pymavlink.dialects.v20 import common
from log_process import ModelLogReader
from replay_log import mav_event

MODEL_DIR = (Path(__file__).with_name("model") if getattr(sys, "frozen", False)
             else Path(__file__).resolve().parents[2] / "src/FirmwarePlugin/PX4/model")
WINDOW = MODEL_DIR / "ShengtaiWindow.qml"


class Telemetry:
    def __init__(self, window, system_id):
        self.window = window
        self.system_id = system_id
        self.last_heartbeat = None

    def receive(self, msg):
        event = mav_event(msg)
        if event is None:
            return
        if self.system_id is None:
            self.system_id = msg.get_srcSystem()
        if msg.get_srcSystem() != self.system_id:
            return
        self.window.setProperty("vehicleId", self.system_id)
        if event[0] == "position":
            # QML uses NaN for an unavailable numeric sample.
            self.window.pushPosition(*(n if n is not None else float("nan") for n in event[1:4]))
        elif event[0] == "mode":
            self.last_heartbeat = time.monotonic()
            self.window.setProperty("modeText", event[1])
            self.window.setProperty("armText", event[2])
        else:
            self.window.pushAttitude(*event[1:])

    def expire_heartbeat(self):
        if self.last_heartbeat is not None and time.monotonic() - self.last_heartbeat > 4:
            self.window.setProperty("modeText", "")
            self.window.setProperty("armText", "")
            self.last_heartbeat = None


class LocalForward:
    def __init__(self, port, telemetry):
        self.telemetry = telemetry
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", port))
        self.socket.setblocking(False)
        self.decoder = common.MAVLink(None)
        self.decoder.robust_parsing = True
        self.telemetry.window.setProperty("inputName", f"QGC 数传转发  ·  127.0.0.1:{port}")

    def tick(self):
        # Bound the work per GUI tick even if a sender floods the local socket.
        until = time.monotonic() + 0.008
        while time.monotonic() < until:
            try:
                data = self.socket.recv(65535)
            except BlockingIOError:
                break
            for msg in self.decoder.parse_buffer(data) or ():
                self.telemetry.receive(msg)
        self.telemetry.expire_heartbeat()

    def close(self):
        self.socket.close()


class RosSsh:
    def __init__(self, host, telemetry):
        if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.@-]*", host):
            raise ValueError("请输入 SSH 主机名或 SSH 配置中的别名")
        self.telemetry = telemetry
        self.decoder = common.MAVLink(None)
        self.decoder.robust_parsing = True
        self.process = QProcess()
        self.process.readyReadStandardOutput.connect(self.read_frames)
        self.process.readyReadStandardError.connect(self.read_error)
        self.process.finished.connect(self.disconnected)
        self.process.errorOccurred.connect(self.disconnected)
        self.telemetry.window.setProperty("inputName", "鲁班猫 SSH  ·  " + host)
        script = Path(__file__).with_name("ros_attitude.py").read_bytes()
        encoded = base64.b64encode(script).decode("ascii")
        code = f"import base64; exec(compile(base64.b64decode('{encoded}'), '<observer>', 'exec'))"
        shell = "source /opt/ros/noetic/setup.bash && exec python3 -u -c " + shlex.quote(code)
        self.process.start("ssh", ["-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                                   "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
                                   host, "bash -lc " + shlex.quote(shell)])

    def read_frames(self):
        while self.process.canReadLine():
            line = bytes(self.process.readLine()).strip()
            if line.startswith(b"MAV "):
                packet = bytes.fromhex(line[4:].decode("ascii"))
                for msg in self.decoder.parse_buffer(packet) or ():
                    self.telemetry.receive(msg)

    def read_error(self):
        detail = bytes(self.process.readAllStandardError()).decode(errors="replace").strip()
        if detail and sys.stderr is not None:
            print(detail, file=sys.stderr, flush=True)

    def disconnected(self, *_):
        self.telemetry.window.setProperty("inputIssue", "SSH 已断开")
        self.telemetry.window.setProperty("armText", "")
        self.telemetry.window.setProperty("modeText", "")

    def tick(self):
        self.telemetry.expire_heartbeat()

    def close(self):
        self.process.closeWriteChannel()
        if self.process.state() != QProcess.ProcessState.NotRunning and not self.process.waitForFinished(600):
            self.process.kill()
            self.process.waitForFinished(600)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?", type=Path, help="Replay a QGC .tlog, ROS 1 .bag or PX4 .ulg")
    parser.add_argument("--port", type=int, default=14445, choices=range(1, 65536), metavar="PORT")
    parser.add_argument("--system-id", type=int, choices=range(1, 256), metavar="ID")
    parser.add_argument("--ssh", metavar="HOST", help="Read /mavlink/from over an existing LubanCat SSH connection")
    args = parser.parse_args()
    os.environ.setdefault("QT_QUICK_CONTROLS_STYLE", "Basic")
    app = QApplication(sys.argv[:1])
    app.setOrganizationName("LubanCat")
    app.setApplicationName("ShengtaiModelViewer")
    app.setApplicationDisplayName("轨迹姿态3D回放")
    app.setWindowIcon(QIcon(str(Path(__file__).with_name("ShengtaiFlightViewer.ico"))))
    qmlRegisterType(ModelLogReader, "QGroundControl.ModelReplay", 1, 0, "ModelLogReader")
    engine = QQmlApplicationEngine()
    engine.load(QUrl.fromLocalFile(str(WINDOW)))
    if not engine.rootObjects():
        QMessageBox.critical(None, "飞机模型", "未能加载三维窗口，请检查 Qt Quick 3D 安装。")
        return 1
    window = engine.rootObjects()[0]
    window.setProperty("requestedSystem", args.system_id or 0)
    telemetry = Telemetry(window, args.system_id)
    source = None
    timer = QTimer()

    def start_live():
        nonlocal source
        if source is not None:
            return
        try:
            source = RosSsh(args.ssh, telemetry) if args.ssh else LocalForward(args.port, telemetry)
        except (OSError, ValueError) as error:
            window.setProperty("inputIssue", "实时连接不可用")
            window.setProperty("inputName", str(error))
            return
        window.setProperty("inputIssue", "")
        timer.timeout.connect(source.tick)
        timer.start(15)
        app.aboutToQuit.connect(source.close)

    window.liveRequested.connect(start_live)
    window.show()
    if args.log:
        window.openReplay(QUrl.fromLocalFile(str(args.log.resolve())))
    else:
        start_live()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
