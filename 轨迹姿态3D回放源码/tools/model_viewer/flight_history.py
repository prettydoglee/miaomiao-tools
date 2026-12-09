"""Whole-session measurement histories for the viewer's six clickable readouts."""
from array import array
from bisect import bisect_left
import math
from pathlib import Path
import threading

import numpy as np
from PySide6.QtCore import QObject, QUrl, Slot

from replay_log import bag_events, tlog_events, ulg_events


def angles(event):
    norm = math.hypot(*event[1:5])
    if not 0.5 <= norm <= 1.5:
        return None
    w, x, y, z = (v / norm for v in event[1:5])
    sine = min(1.0, max(-1.0, 2 * (w*y - z*x)))
    pitch = math.degrees(math.asin(sine))
    if abs(sine) > 0.99995:
        return math.nan, pitch, math.nan
    roll = math.degrees(math.atan2(2*(w*x + y*z), 1-2*(x*x + y*y)))
    yaw = math.degrees(math.atan2(2*(w*z + x*y), 1-2*(y*y + z*z))) % 360
    return roll, pitch, yaw


class MeasurementHistory:
    def __init__(self):
        self._lock = threading.Lock()
        self._origin = None
        self._end = 0.0
        # Angles and native gyro samples can run on different clocks in a ULog.
        self._groups = [tuple(array("d") for _ in range(4)) for _ in range(2)]
        self.version = 0

    def _append(self, group, stamp, values):
        if self._origin is None:
            self._origin = stamp
        t = stamp - self._origin
        if t < 0 or (group[0] and t < group[0][-1]):
            return
        group[0].append(t)
        for column, value in zip(group[1:], values):
            column.append(value)
        self._end = max(self._end, t)
        self.version += 1

    def pose(self, stamp, event, include_rates=True):
        values = angles(event)
        if values is None:
            return
        with self._lock:
            self._append(self._groups[0], stamp, values)
            if include_rates:
                self._append(self._groups[1], stamp, self._degrees(event[5:8]))

    @staticmethod
    def _degrees(values):
        return tuple(math.degrees(v) if v is not None and math.isfinite(v) else math.nan for v in values)

    def rates(self, stamp, values):
        with self._lock:
            self._append(self._groups[1], stamp, self._degrees(values))

    def _columns(self, channel):
        group = self._groups[channel // 3]
        return group[0], group[1 + channel % 3]

    def nearest(self, channel, second):
        with self._lock:
            times, values = self._columns(channel)
            if not times or not times[0] <= second <= times[-1]:
                return {}
            right = min(bisect_left(times, second), len(times)-1)
            left = max(0, right-1)
            i = left if second - times[left] < times[right] - second else right
            if abs(times[i]-second) > 1 or not math.isfinite(values[i]):
                return {}
            return {"t": times[i], "y": values[i]}

    def plot(self, channel, width):
        with self._lock:
            times, values = self._columns(channel)
            t = np.frombuffer(times, dtype=np.float64).copy()
            y = np.frombuffer(values, dtype=np.float64).copy()
            duration = self._end
        valid = np.flatnonzero(np.isfinite(y))
        if not len(valid):
            return {"status": "暂无该通道的有效数据", "lines": [], "count": 0}
        cuts = (np.diff(valid) > 1) | (np.diff(t[valid]) > 2)
        if channel in (0, 2):
            cuts |= np.abs(np.diff(y[valid])) > 180
        lines = []
        for run in np.split(valid, np.flatnonzero(cuts) + 1):
            if len(run) > 2 * width:
                # Min/max in each screen column retain short peaks across the full flight.
                bins = (t[run] * width / max(duration, 1e-9)).astype(np.int64)
                keep = [run[0], run[-1]]
                for indexes in np.split(run, np.flatnonzero(np.diff(bins)) + 1):
                    bucket = y[indexes]
                    keep.extend((indexes[bucket.argmin()], indexes[bucket.argmax()]))
                run = np.unique(keep)
            lines.append(np.column_stack((t[run], y[run])).ravel().tolist())
        return {"status": "", "lines": lines, "count": int(len(valid)), "duration": duration,
                "minimum": float(y[valid].min()), "maximum": float(y[valid].max())}


def read_history(path, system, stop):
    history = MeasurementHistory()
    native_gyro = path.suffix.lower() == ".ulg"
    if native_gyro:
        events = ulg_events(path, raw_rates=True)
    elif path.suffix.lower() == ".bag":
        events = bag_events(path, references=False)
    else:
        events = tlog_events(path)
    try:
        for stamp, vehicle, event in events:
            if stop.is_set():
                return None
            if system and system != vehicle:
                continue
            if event[0] == "rates":
                history.rates(stamp, event[1:])
            elif event[0] == "pose" and 0.5 <= math.hypot(*event[1:5]) <= 1.5:
                if not system:
                    system = vehicle
                history.pose(stamp, event, include_rates=not native_gyro)
    finally:
        events.close()
    return history


class HistoryProvider(QObject):
    def __init__(self, live, parent=None):
        super().__init__(parent)
        self.live = live
        self._active = live
        self._file = None
        self._stop = threading.Event()
        self._status = ""
        self._lock = threading.Lock()
        self._last_plot = None

    @Slot(QUrl, int)
    def selectSource(self, url, system):
        path = Path(url.toLocalFile()) if url.isLocalFile() else None
        try:
            key = (path, system, path.stat().st_mtime_ns) if path else None
        except OSError:
            key = (path, system, None)
        with self._lock:
            if key == self._file:
                return
            self._stop.set()
            self._stop = stop = threading.Event()
            self._file = key
            self._last_plot = None
            self._active = None if path else self.live
            self._status = "正在读取整份日志…" if path else ""
        if path:
            def load():
                try:
                    result = read_history(path, system, stop)
                    error = ""
                except Exception as exc:
                    result, error = None, f"曲线读取失败 · {exc}"
                with self._lock:
                    if not stop.is_set():
                        self._active, self._status = result, error
            threading.Thread(target=load, name="Flight curve reader", daemon=True).start()

    @Slot(int, int, result="QVariantMap")
    def frame(self, channel, width):
        width = max(32, min(width, 2500))
        with self._lock:
            data, status = self._active, self._status
            key = (data, data.version if data else 0, status, channel, width)
            if key == self._last_plot:
                return {"unchanged": True}
            self._last_plot = key
        if data is None:
            return {"status": status, "lines": [], "count": 0}
        return data.plot(channel, width)

    @Slot(int, float, result="QVariantMap")
    def nearest(self, channel, second):
        with self._lock:
            data = self._active
        return data.nearest(channel, second) if data is not None else {}

    def close(self):
        with self._lock:
            self._stop.set()
