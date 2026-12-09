"""Keep the full flight recording and present the latest measurements once per GUI frame."""
from dataclasses import dataclass, replace
import math
from pathlib import Path
from threading import Lock
import time

from PySide6.QtCore import QUrl

from flight_recorder import FlightRecorder, HEARTBEAT_TIMEOUT
from replay_log import mav_event


@dataclass
class LiveState:
    vehicle: int = 0
    mode: tuple | None = None
    pose: tuple | None = None
    position: tuple | None = None
    poses: int = 0
    positions: int = 0
    breaks: int = 0
    recording: bool = False
    status: str = ""
    latest: Path | None = None
    issue: str = ""


class Telemetry:
    def __init__(self, window, system_id, directory):
        self.window = window
        self.system_id = system_id
        self.recorder = FlightRecorder(directory, system_id)
        self._lock = Lock()
        self._state = LiveState(status=self.recorder.status, latest=self.recorder.latest)
        self._last_quaternion = None
        self._latest = None
        self._properties = {}
        self._rate_time = time.monotonic()
        self._rate_counts = (0, 0)
        self.resume_display()
        self._set("captureEnabled", True)
        self._set("flightDirectory", QUrl.fromLocalFile(str(directory)))
        self.present()

    def receive(self, msg, now=None):
        """Called only by the input source. Never touch a Qt object here."""
        vehicle = msg.get_srcSystem()
        if self.system_id is not None and vehicle != self.system_id:
            return
        event = mav_event(msg)
        if event is None:
            return
        if self.system_id is None:
            self.system_id = vehicle
            self.recorder.select_vehicle(vehicle)
        now = time.monotonic() if now is None else now
        kind = event[0]
        valid_pose = kind == "pose" and 0.5 <= math.hypot(*event[1:5]) <= 1.5
        self.recorder.accept(msg, kind, now, valid_pose)
        use_pose = valid_pose
        if valid_pose:
            boot_ms = msg.time_boot_ms
            if event[-1]:
                self._last_quaternion = now, boot_ms
            elif self._last_quaternion:
                arrived, quat_ms = self._last_quaternion
                # Signed difference across the 32-bit boot clock rollover.
                age_ms = (boot_ms - quat_ms + 2**31) % 2**32 - 2**31
                use_pose = now - arrived >= 0.05 or age_ms > 50
        with self._lock:
            state = self._state
            state.vehicle = vehicle
            state.status, state.latest = self.recorder.status, self.recorder.latest
            state.recording = self.recorder.recording
            if kind == "mode":
                state.mode = (now, event)
            elif kind == "position":
                if event[1] is None or (state.position and now - state.position[0] > 2):
                    state.breaks += 1
                state.position = (now, event)
                state.positions += 1
            elif use_pose:
                state.pose = (now, event)
                state.poses += 1

    def disconnect(self, issue=""):
        self.recorder.disconnect()
        self._last_quaternion = None
        with self._lock:
            state = self._state
            state.status, state.latest = self.recorder.status, self.recorder.latest
            state.recording = False
            state.issue = issue
            state.mode = state.pose = state.position = None
            state.breaks += 1

    def _set(self, name, value):
        if self._properties.get(name) != value:
            self.window.setProperty(name, value)
            self._properties[name] = value

    def resume_display(self):
        self._shown_poses = self._shown_positions = self._shown_breaks = -1
        self._pose_time = self._position_time = None

    @staticmethod
    def _blend_ms(stamp, previous):
        if previous is None:
            return 0
        interval = (stamp - previous) * 1000
        return min(100, int(interval) - 8) if 35 <= interval <= 1000 else 0

    def present(self, now=None):
        """Called by Qt. Reading a burst never creates a backlog of GUI calls."""
        now = time.monotonic() if now is None else now
        with self._lock:
            state = replace(self._state)
        self._set("vehicleId", state.vehicle)
        mode = state.mode[1] if state.mode and now - state.mode[0] <= HEARTBEAT_TIMEOUT else None
        self._set("modeText", mode[1] if mode else "")
        self._set("armText", mode[2] if mode else "")
        status = "正在记录 · 心跳中断，等待上锁确认" if state.recording and mode is None else state.status
        self._set("flightStatus", status)
        if state.latest != self._latest:
            self._latest = state.latest
            self._set("lastFlightUrl", QUrl.fromLocalFile(str(state.latest)) if state.latest else QUrl())
        if state.issue:
            self._set("inputIssue", state.issue)
        elapsed = now - self._rate_time
        if elapsed >= 1:
            poses, positions = self._rate_counts
            self._set("liveRates", f"姿态 {(state.poses - poses) / elapsed:.0f} Hz  ·  位置 {(state.positions - positions) / elapsed:.0f} Hz")
            self._rate_time, self._rate_counts = now, (state.poses, state.positions)
        if self.window.property("replay"):
            return
        if self._shown_breaks != state.breaks:
            if self._shown_breaks >= 0:
                self.window.breakLiveTrail()
            self._shown_breaks = state.breaks
            self._position_time = None
        if state.pose and self._shown_poses != state.poses:
            stamp, event = state.pose
            self._shown_poses = state.poses
            if now - stamp <= 2:
                self.window.setProperty("liveAttitudeBlendMs", self._blend_ms(stamp, self._pose_time))
                self.window.applyAttitude(*event[1:], max(0.0, now - stamp) * 1000, True)
                self._pose_time = stamp
        if state.position and self._shown_positions != state.positions:
            stamp, event = state.position
            self._shown_positions = state.positions
            if now - stamp <= 2:
                self.window.setProperty("livePositionBlendMs", self._blend_ms(stamp, self._position_time))
                xyz = (n if n is not None else math.nan for n in event[1:4])
                self.window.applyPosition(*xyz, False, max(0.0, now - stamp) * 1000)
                self._position_time = stamp if event[1] is not None else None
