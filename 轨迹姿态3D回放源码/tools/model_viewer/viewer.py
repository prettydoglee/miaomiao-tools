"""Show live aircraft attitude or replay a local flight log."""
import argparse
import base64
import errno
import json
import os
from pathlib import Path
import re
import shlex
import socket
import sys
import threading

from PySide6.QtCore import QProcess, QStandardPaths, Qt, QTimer, QUrl
from PySide6.QtGui import QIcon
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtWidgets import QApplication, QMessageBox
from pymavlink.dialects.v20 import common
from live_telemetry import Telemetry
from flight_history import HistoryProvider
from log_process import ModelLogReader

MODEL_DIR = (Path(__file__).with_name("model") if getattr(sys, "frozen", False)
             else Path(__file__).resolve().parents[2] / "src/FirmwarePlugin/PX4/model")
WINDOW = MODEL_DIR / "ShengtaiWindow.qml"


class LocalForward:
    def __init__(self, port, telemetry):
        self.telemetry = telemetry
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
            self.socket.bind(("127.0.0.1", port))
            self.socket.settimeout(0.15)
        except OSError:
            self.socket.close()
            raise
        self.decoder = common.MAVLink(None)
        self.decoder.robust_parsing = True
        self.telemetry.window.setProperty("inputName", f"QGC 数传转发  ·  127.0.0.1:{port}")
        self.stopping = threading.Event()
        self.worker = threading.Thread(target=self._receive, name="QGC telemetry", daemon=True)
        self.worker.start()

    def _receive(self):
        issue = ""
        try:
            while not self.stopping.is_set():
                try:
                    data = self.socket.recv(65535)
                except TimeoutError:
                    continue
                for msg in self.decoder.parse_buffer(data) or ():
                    self.telemetry.receive(msg)
        except OSError as error:
            issue = f"数传接收中断 · {error}"
        finally:
            self.socket.close()
            self.telemetry.disconnect(issue)

    def tick(self):
        self.telemetry.present()

    def close(self):
        self.stopping.set()
        self.worker.join()


class RosSsh:
    def __init__(self, host, telemetry, references_only=False):
        if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.@-]*", host):
            raise ValueError("请输入 SSH 主机名或 SSH 配置中的别名")
        self.telemetry = telemetry
        self.references_only = references_only
        self.received_reference = False
        self.decoder = common.MAVLink(None)
        self.decoder.robust_parsing = True
        self.process = QProcess()
        self.process.readyReadStandardOutput.connect(self.read_frames)
        self.process.readyReadStandardError.connect(self.read_error)
        self.process.finished.connect(self.disconnected)
        self.process.errorOccurred.connect(self.disconnected)
        if references_only:
            self.telemetry.window.setProperty("referenceLinkStatus", "正在连接鲁班猫")
        else:
            self.telemetry.window.setProperty("inputName", "鲁班猫 SSH  ·  " + host)
        script = Path(__file__).with_name("ros_attitude.py").read_bytes()
        encoded = base64.b64encode(script).decode("ascii")
        code = f"import base64; exec(compile(base64.b64decode('{encoded}'), '<observer>', 'exec'))"
        shell = "source /opt/ros/noetic/setup.bash && exec python3 -u -c " + shlex.quote(code)
        if references_only:
            shell += " --reference-only"
        self.process.start("ssh", ["-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                                   "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
                                   host, "bash -lc " + shlex.quote(shell)])

    def read_frames(self):
        while self.process.canReadLine():
            line = bytes(self.process.readLine()).strip()
            if line.startswith(b"REF "):
                vehicle, stamp, n, e, d, segment = json.loads(line[4:])
                self.telemetry.receive_mpc(vehicle, stamp, n, e, d, segment)
                if self.references_only and not self.received_reference:
                    self.received_reference = True
                    self.telemetry.window.setProperty("referenceLinkStatus", "已连接鲁班猫")
            elif line.startswith(b"MAV ") and not self.references_only:
                packet = bytes.fromhex(line[4:].decode("ascii"))
                for msg in self.decoder.parse_buffer(packet) or ():
                    self.telemetry.receive(msg)

    def read_error(self):
        detail = bytes(self.process.readAllStandardError()).decode(errors="replace").strip()
        if detail and sys.stderr is not None:
            print(detail, file=sys.stderr, flush=True)

    def disconnected(self, *_):
        self.read_frames()
        if self.references_only:
            self.telemetry.window.setProperty("referenceLinkStatus", "参考 SSH 已断开")
        else:
            self.telemetry.disconnect("SSH 已断开")

    def tick(self):
        self.telemetry.present()

    def close(self):
        self.process.closeWriteChannel()
        if self.process.state() != QProcess.ProcessState.NotRunning and not self.process.waitForFinished(600):
            self.process.kill()
            self.process.waitForFinished(600)
        if not self.references_only:
            self.telemetry.disconnect()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?", type=Path, help="Replay a QGC .tlog, ROS 1 .bag or PX4 .ulg")
    parser.add_argument("--port", type=int, default=14445, choices=range(1, 65536), metavar="PORT")
    parser.add_argument("--system-id", type=int, choices=range(1, 256), metavar="ID")
    parser.add_argument("--ssh", metavar="HOST", help="Read /mavlink/from over an existing LubanCat SSH connection")
    parser.add_argument("--flights-dir", type=Path, metavar="DIR", help="Folder for automatically recorded flight clips")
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
    documents = QStandardPaths.writableLocation(QStandardPaths.StandardLocation.DocumentsLocation)
    directory = args.flights_dir or Path(documents) / "轨迹姿态3D回放" / "航段"
    telemetry = Telemetry(window, args.system_id, directory.resolve())
    history_provider = HistoryProvider(telemetry.history, app)
    window.setProperty("historyProvider", history_provider)
    app.aboutToQuit.connect(history_provider.close)
    source = None
    reference_link = None
    timer = QTimer()
    timer.setTimerType(Qt.TimerType.PreciseTimer)

    def set_reference_link(enabled):
        nonlocal reference_link
        if reference_link is not None:
            reference_link.close()
            reference_link = None
        window.setProperty("referenceLinkStatus", "")
        if enabled:
            reference_link = RosSsh("lubancat", telemetry, references_only=True)

    def start_live():
        nonlocal source
        telemetry.resume_display()
        if source is not None:
            return
        try:
            source = RosSsh(args.ssh, telemetry) if args.ssh else LocalForward(args.port, telemetry)
        except (OSError, ValueError) as error:
            in_use = getattr(error, "errno", None) in (errno.EADDRINUSE, 10048)
            issue = f"端口 {args.port} 已占用，请关闭旧的实时查看器" if in_use else "实时连接不可用"
            window.setProperty("inputIssue", issue)
            window.setProperty("inputName", str(error))
            return
        window.setProperty("inputIssue", "")
        window.setProperty("canConnectReference", not args.ssh)
        timer.timeout.connect(source.tick)
        timer.start(16)
        app.aboutToQuit.connect(source.close)

    window.liveRequested.connect(start_live)
    window.referenceLinkRequested.connect(set_reference_link)
    app.aboutToQuit.connect(lambda: set_reference_link(False))
    window.show()
    if args.log:
        window.openReplay(QUrl.fromLocalFile(str(args.log.resolve())))
    else:
        start_live()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
