"""Qt adapter for the same playback worker used by the embedded QGC window."""
import json
from pathlib import Path
import sys
import time

from PySide6.QtCore import QObject, QProcess, QUrl, Signal, Slot


class ModelLogReader(QObject):
    line = Signal(str)
    failed = Signal(str)
    finished = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.process = QProcess(self)
        self.stopped = False
        self.process.readyReadStandardOutput.connect(self.read_lines)
        self.process.finished.connect(self.process_finished)
        self.process.errorOccurred.connect(self.process_error)

    @Slot(QUrl, int)
    def start(self, url, system_id):
        if getattr(sys, "frozen", False):
            args = ["--replay-worker"]
        else:
            args = ["-B", "-u", str(Path(__file__).with_name("replay_log.py"))]
        self.process.start(sys.executable, args + [url.toLocalFile(), str(system_id), "--indexed"])

    @Slot(result=float)
    def clock(self):
        return time.monotonic()

    @Slot(int, float, float)
    def requestFrame(self, revision, previous, target):
        command = json.dumps([revision, previous, target], allow_nan=False) + "\n"
        self.process.write(command.encode("ascii"))

    @Slot()
    def read_lines(self):
        while not self.stopped and self.process.canReadLine():
            self.line.emit(bytes(self.process.readLine()).decode("utf-8").strip())

    @Slot(int, QProcess.ExitStatus)
    def process_finished(self, *_):
        self.read_lines()
        if not self.stopped:
            detail = bytes(self.process.readAllStandardError()).decode(errors="replace").strip()
            if detail:
                self.failed.emit(detail)
            else:
                self.finished.emit()

    @Slot(QProcess.ProcessError)
    def process_error(self, error):
        if not self.stopped and error == QProcess.ProcessError.FailedToStart:
            self.failed.emit(self.process.errorString())

    @Slot()
    def stop(self):
        self.stopped = True
        if self.process.state() != QProcess.ProcessState.NotRunning:
            self.process.kill()
            self.process.waitForFinished(1000)
