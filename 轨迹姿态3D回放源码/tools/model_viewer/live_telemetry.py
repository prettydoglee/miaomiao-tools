"""Keep the full flight recording and present the latest measurements once per GUI frame."""
from dataclasses import dataclass, replace
import math
from pathlib import Path
from threading import Lock
import time

from PySide6.QtCore import QUrl
from pymavlink.dialects.v20 import common

from flight_recorder import FlightRecorder, HEARTBEAT_TIMEOUT
from flight_history import MeasurementHistory
from replay_log import mav_event


@dataclass
class LiveState:
    vehicle: int = 0
    mode: tuple | None = None
    pose: tuple | None = None
    position: tuple | None = None
    reference: tuple | None = None
    poses: int = 0
    positions: int = 0
    breaks: int = 0
    references: int = 0
    reference_breaks: int = 0
    recording: bool = False
    status: str = ""
    latest: Path | None = None
    issue: str = ""


class Telemetry:
    def __init__(self, window, system_id, directory):
        self.window = window
        self.system_id = system_id
        self.recorder = FlightRecorder(directory, system_id)
        self.history = MeasurementHistory()
        self._lock = Lock()
        self._ingest = Lock()
        self._reference_encoder = common.MAVLink(None, srcComponent=common.MAV_COMP_ID_ONBOARD_COMPUTER)
        self._reference_segment = None
        self._last_mpc = -math.inf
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
        """The optional ROS reference and QGC input share one ordered recorder."""
        with self._ingest:
            self._receive(msg, now)

    def receive_mpc(self, vehicle, stamp_us, n, e, d, segment):
        # ROS reference points stay on this PC. A named debug record lets one
        # self-contained tlog preserve them alongside the original FC frames.
        with self._ingest:
            if self.system_id is None or vehicle != self.system_id:
                return
            encoder = self._reference_encoder
            encoder.srcSystem = vehicle
            xyz = tuple(math.nan if v is None else float(v) for v in (n, e, d))
            points = [xyz]
            if self._reference_segment is not None and segment != self._reference_segment:
                points.insert(0, (math.nan,) * 3)
            self._reference_segment = segment
            for point in points:
                msg = encoder.debug_vect_encode(b"MPC_REF", stamp_us, *point)
                msg.pack(encoder)
                encoder.seq = (encoder.seq + 1) % 256
                self._receive(msg)

    def _receive(self, msg, now=None):
        vehicle = msg.get_srcSystem()
        if self.system_id is not None and vehicle != self.system_id:
            return
        event = mav_event(msg)
        if event is None:
            return
        if self.system_id is None:
            if event[0] == "reference":
                return
            self.system_id = vehicle
            self.recorder.select_vehicle(vehicle)
        now = time.monotonic() if now is None else now
        kind = event[0]
        valid_pose = kind == "pose" and 0.5 <= math.hypot(*event[1:5]) <= 1.5
        self.recorder.accept(msg, kind, now, valid_pose)
        if kind == "reference":
            if event[4] == "MPC 参考":
                self._last_mpc = now
            elif now - self._last_mpc <= 2:
                return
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
        if valid_pose:
            self.history.pose(now, event)
        with self._lock:
            state = self._state
            state.vehicle = vehicle
            state.status, state.latest = self.recorder.status, self.recorder.latest
            state.recording = self.recorder.recording
            if kind == "mode":
                state.mode = (now, event)
            elif kind == "reference":
                if event[1] is None or (state.reference and
                        (now - state.reference[0] > 2 or state.reference[1][4:] != event[4:])):
                    state.reference_breaks += 1
                state.reference = (now, event)
                state.references += 1
            elif kind == "position":
                if event[1] is None or (state.position and now - state.position[0] > 2):
                    state.breaks += 1
                state.position = (now, event)
                state.positions += 1
            elif use_pose:
                state.pose = (now, event)
                state.poses += 1

    def disconnect(self, issue=""):
        with self._ingest:
            self.recorder.disconnect()
            self._last_quaternion = self._reference_segment = None
            self._last_mpc = -math.inf
            with self._lock:
                state = self._state
                state.status, state.latest = self.recorder.status, self.recorder.latest
                state.recording = False
                state.issue = issue
                state.mode = state.pose = state.position = state.reference = None
                state.breaks += 1
                state.reference_breaks += 1

    def _set(self, name, value):
        if self._properties.get(name) != value:
            self.window.setProperty(name, value)
            self._properties[name] = value

    def resume_display(self):
        self._shown_poses = self._shown_positions = self._shown_breaks = -1
        self._shown_refs = self._shown_ref_breaks = -1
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
        if self._shown_ref_breaks != state.reference_breaks:
            if self._shown_ref_breaks >= 0:
                self.window.breakLiveReference()
            self._shown_ref_breaks = state.reference_breaks
        if state.reference and self._shown_refs != state.references:
            stamp, event = state.reference
            self._shown_refs = state.references
            if now - stamp <= 2:
                xyz = (n if n is not None else math.nan for n in event[1:4])
                self.window.applyReference(*xyz, *event[4:])
