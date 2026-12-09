"""Record the selected autopilot's live viewer messages between arming heartbeats."""
from datetime import datetime
from pathlib import Path
import struct
import tempfile
import time

from pymavlink.dialects.v20 import common


HEARTBEAT_TIMEOUT = 4.0


class FlightRecorder:
    def __init__(self, directory: Path, system_id=None):
        self.directory = directory
        self.status = "等待解锁心跳"
        self._file = None
        self._armed = None
        self._heartbeat = None
        self.select_vehicle(system_id)

    @property
    def recording(self):
        return self._file is not None

    def select_vehicle(self, system_id):
        self.latest = None
        try:
            vehicle = "*" if system_id is None else str(system_id)
            clips = (p for p in self.directory.glob(f"航段-*_飞机{vehicle}_*.tlog")
                     if not p.stem.endswith(("_未见上锁", "_无有效姿态")))
            self.latest = max(clips, key=lambda p: p.stat().st_mtime_ns, default=None)
        except OSError:
            # A fresh recording gets its own error message if storage is still unavailable.
            pass

    def _start(self, system_id, now, joined):
        self.directory.mkdir(parents=True, exist_ok=True)
        self._wall_us = time.time_ns() // 1000
        stamp = datetime.fromtimestamp(self._wall_us / 1e6).strftime("%Y%m%d-%H%M%S")
        self._file = tempfile.NamedTemporaryFile(
            mode="wb", dir=self.directory, prefix=f"航段-{stamp}_飞机{system_id}_",
            suffix=".part", delete=False)
        self._start_time = self._last_flush = now
        self._joined = joined
        self._gap = False
        self._has_pose = False
        self.status = "正在记录航段" + (" · 接入时已解锁" if joined else "")

    def _finish(self, disarmed):
        stream = self._file
        if stream is None:
            return
        self._file = None
        stream.close()
        path = Path(stream.name)
        notes = []
        if self._joined:
            notes.append("中途接入")
        if self._gap:
            notes.append("心跳中断")
        if not disarmed:
            notes.append("未见上锁")
        if not self._has_pose:
            notes.append("无有效姿态")
        name = "_".join([path.stem, *notes])
        saved = path.rename(path.with_name(name + ".tlog"))
        if not self._has_pose:
            self.status = "已保存接收数据，缺少可回放的姿态"
        elif disarmed:
            self.latest = saved
            self.status = "航段已保存" + (" · " + "、".join(notes) if notes else "")
        else:
            self.status = "已保存未结束的航段"

    def _failed(self, error):
        if self._file is not None:
            try:
                self._file.close()
            except OSError:
                pass
            self._file = None
        self.status = f"航段保存失败 · {error}"

    def accept(self, msg, kind, now, valid_pose):
        heartbeat = kind == "mode"
        disarmed = False
        try:
            if heartbeat:
                armed = bool(msg.base_mode & common.MAV_MODE_FLAG_SAFETY_ARMED)
                gap = self._heartbeat is None or now - self._heartbeat > HEARTBEAT_TIMEOUT
                start = armed and self._armed is not True
                disarmed = not armed and self._armed is True
                self._armed, self._heartbeat = armed, now
                if start:
                    self._start(msg.get_srcSystem(), now, joined=gap)
                elif self._file is not None and gap:
                    self._gap = True
                    self.status = "正在记录航段 · 心跳曾中断"
            if self._file is None:
                return
            # QGC tlog: big-endian UTC microseconds followed by the original MAVLink frame.
            # Derive elapsed time from the monotonic clock even if Windows adjusts UTC.
            stamp = self._wall_us + int((now - self._start_time) * 1e6)
            self._file.write(struct.pack(">Q", stamp & ~3) + msg.get_msgbuf())
            self._has_pose |= valid_pose
            if disarmed:
                self._finish(True)
            elif now - self._last_flush >= 1:
                self._file.flush()
                self._last_flush = now
        except OSError as error:
            self._failed(error)

    def disconnect(self):
        try:
            self._finish(False)
        except OSError as error:
            self._failed(error)
        self._armed = self._heartbeat = None
