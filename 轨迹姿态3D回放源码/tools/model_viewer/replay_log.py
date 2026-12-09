"""Play measured attitude from a local flight log. Stdout is a JSON-lines stream."""
from bisect import bisect_right
from contextlib import closing
import heapq
import json
import math
from operator import itemgetter
from pathlib import Path
import sys
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import common


def euler_quaternion(roll, pitch, yaw):
    cr, cp, cy = (math.cos(v / 2) for v in (roll, pitch, yaw))
    sr, sp, sy = (math.sin(v / 2) for v in (roll, pitch, yaw))
    return (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)


def flight_mode(msg):
    if msg.autopilot == common.MAV_AUTOPILOT_PX4 and msg.base_mode & common.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED:
        main, sub = (msg.custom_mode >> 16) & 255, (msg.custom_mode >> 24) & 255
        for name, (_, main_id, sub_id) in mavutil.px4_map.items():
            if (main, sub) == (main_id, sub_id):
                return name
        return f"PX4 {main}.{sub}"
    return mavutil.mode_string_v10(msg)


def mav_event(msg):
    kind = msg.get_type()
    if (kind == "DEBUG_VECT" and msg.get_srcComponent() == common.MAV_COMP_ID_ONBOARD_COMPUTER
            and msg.name == "MPC_REF"):
        return reference_event((msg.x, msg.y, msg.z), "MPC 参考")
    if msg.get_srcComponent() != common.MAV_COMP_ID_AUTOPILOT1:
        return None
    if kind == "POSITION_TARGET_LOCAL_NED":
        valid = msg.coordinate_frame == common.MAV_FRAME_LOCAL_NED and not (msg.type_mask & 7)
        return reference_event((msg.x, msg.y, msg.z) if valid else (None, None, None), "飞控位置目标")
    if kind == "LOCAL_POSITION_NED":
        xyz = (msg.x, msg.y, msg.z)
        return ("position", *(xyz if all(map(math.isfinite, xyz)) else (None, None, None)), False)
    if kind == "HEARTBEAT" and msg.type != common.MAV_TYPE_GCS and msg.autopilot != common.MAV_AUTOPILOT_INVALID:
        return ("mode", flight_mode(msg), "已解锁" if msg.base_mode & 128 else "已锁定")
    if kind == "ATTITUDE_QUATERNION":
        quat = (msg.q1, msg.q2, msg.q3, msg.q4)
    elif kind == "ATTITUDE" and all(map(math.isfinite, (msg.roll, msg.pitch, msg.yaw))):
        quat = euler_quaternion(msg.roll, msg.pitch, msg.yaw)
    else:
        return None
    return ("pose", *quat, msg.rollspeed, msg.pitchspeed, msg.yawspeed, kind == "ATTITUDE_QUATERNION")


def reference_event(xyz, source, segment=""):
    valid = all(v is not None and math.isfinite(v) for v in xyz)
    return ("reference", *(xyz if valid else (None, None, None)), source, segment)


def tlog_events(path):
    with closing(mavutil.mavlogfile(str(path))) as log:
        last_mpc = {}
        while (msg := log.recv_match()) is not None:
            event = mav_event(msg)
            if event:
                vehicle = msg.get_srcSystem()
                if event[0] == "reference":
                    if event[4] == "MPC 参考":
                        last_mpc[vehicle] = msg._timestamp
                    elif msg._timestamp - last_mpc.get(vehicle, -math.inf) <= 2:
                        continue
                yield msg._timestamp, vehicle, event


def bag_events(path, references=True):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    from ros_attitude import mpc_reference, wire_bytes

    with Reader(path) as bag:
        connections = [c for c in bag.connections if c.topic == "/mavlink/from" and c.msgtype == "mavros_msgs/msg/Mavlink"]
        if not connections:
            raise ValueError("这个 bag 没有 /mavlink/from 飞控遥测话题。")
        debug = [c for c in bag.connections if references and c.topic == "/mpc/debug" and
                 c.msgtype in ("tandem_msgs/msg/PilotDebug", "tandem_msgs/msg/SimpleMpcDebug")]
        store = get_typestore(Stores.ROS1_NOETIC)
        for c in [connections[0], *debug]:
            store.register(get_types_from_msg(c.msgdef.data, c.msgtype))
        decoder = common.MAVLink(None)
        decoder.robust_parsing = True
        systems = set()
        for conn, ns, raw in bag.messages(connections=connections + debug):
            ros = store.deserialize_ros1(raw, conn.msgtype)
            if conn.topic == "/mpc/debug":
                if len(systems) == 1:
                    n, e, d, segment = mpc_reference(ros)
                    yield ns * 1e-9, next(iter(systems)), ("reference", n, e, d, "MPC 参考", segment)
                continue
            if ros.framing_status == 1 and ros.compid == 1 and ros.msgid in (0, 30, 31, 32, 85):
                systems.add(ros.sysid)
                if ros.msgid == 85 and (debug or not references):
                    continue
                msg = decoder.parse_char(wire_bytes(ros))
                event = mav_event(msg) if msg is not None else None
                if event:
                    yield ns * 1e-9, ros.sysid, event


def ulg_events(path, *, raw_rates=False):
    from pyulog import ULog

    names = ["vehicle_attitude", "vehicle_angular_velocity", "vehicle_status", "vehicle_local_position"]
    if not raw_rates:
        names += ["trajectory_setpoint", "vehicle_local_position_setpoint"]
    log = ULog(str(path), names)
    data = {d.name: d.data for d in log.data_list if d.multi_id == 0}
    if "vehicle_attitude" not in data:
        raise ValueError("这个 ULog 没有 vehicle_attitude 实测姿态。")
    sysid = int(log.initial_parameters.get("MAV_SYS_ID", 0))
    attitude = data["vehicle_attitude"]
    velocity = data.get("vehicle_angular_velocity", {})
    status = data.get("vehicle_status", {})

    def poses():
        rates_time = velocity.get("timestamp", ())
        j = -1
        for i, stamp in enumerate(attitude["timestamp"]):
            stamp = int(stamp)
            while j + 1 < len(rates_time) and rates_time[j + 1] <= stamp:
                j += 1
            quat = [float(attitude[f"q[{k}]"][i]) for k in range(4)]
            rates = [None] * 3
            if j >= 0 and stamp - int(rates_time[j]) <= 200000:
                rates = [float(velocity[f"xyz[{k}]"][j]) for k in range(3)]
            yield stamp * 1e-6, sysid, ("pose", *quat, *rates, True)

    def modes():
        nav_modes = {0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "MISSION", 4: "LOITER",
                     5: "RTL", 10: "ACRO", 14: "OFFBOARD", 15: "STABILIZED",
                     17: "TAKEOFF", 18: "LAND"}
        for stamp, nav, arm in zip(status.get("timestamp", ()), status.get("nav_state", ()),
                                   status.get("arming_state", ())):
            yield int(stamp) * 1e-6, sysid, ("mode", nav_modes.get(nav, f"nav_state {nav}"),
                                            {1: "已锁定", 2: "已解锁"}.get(arm, ""))

    def positions():
        local = data.get("vehicle_local_position", {})
        counters = [local[key] for key in ("xy_reset_counter", "z_reset_counter") if key in local]
        flags = [local[key] for key in ("xy_valid", "z_valid") if key in local]
        previous = None
        for i, stamp in enumerate(local.get("timestamp", ())):
            xyz = tuple(float(local[axis][i]) for axis in ("x", "y", "z"))
            current = tuple(counter[i] for counter in counters)
            reset = previous is not None and current != previous
            previous = current
            valid = all(flag[i] for flag in flags) and all(map(math.isfinite, xyz))
            yield int(stamp) * 1e-6, sysid, ("position", *(xyz if valid else (None, None, None)), reset)

    def references():
        import numpy as np
        for name, axes in (("trajectory_setpoint", [f"position[{k}]" for k in range(3)]),
                           ("vehicle_local_position_setpoint", ["x", "y", "z"])):
            target = data.get(name, {})
            if not all(key in target for key in axes):
                continue
            xyz = np.column_stack([target[key] for key in axes])
            if not np.any(np.isfinite(xyz).all(axis=1)):
                continue
            for stamp, point in zip(target["timestamp"], xyz):
                yield int(stamp) * 1e-6, sysid, reference_event(tuple(map(float, point)), "飞控位置目标")
            return

    def rates():
        for i, stamp in enumerate(velocity.get("timestamp", ())):
            yield int(stamp) * 1e-6, sysid, ("rates", *(float(velocity[f"xyz[{k}]"][i]) for k in range(3)))

    if raw_rates:
        yield from heapq.merge(rates(), poses(), key=lambda sample: sample[0])
    else:
        yield from heapq.merge(modes(), positions(), poses(), references(), key=lambda sample: sample[0])


def emit(event):
    print(json.dumps(event, allow_nan=False, separators=(",", ":")), flush=True)


def replay_events(path, requested_system=0):
    """Yield (vehicle, seconds from its first valid pose, event) in playback order."""
    readers = {".tlog": tlog_events, ".bag": bag_events, ".ulg": ulg_events}
    reader = readers.get(path.suffix.lower())
    if reader is None or not path.is_file():
        raise ValueError("请选择已有的 .tlog、.bag 或 .ulg 文件。")
    origin = None
    system = requested_system or None
    preceding = {}
    elapsed = 0.0
    for stamp, sysid, event in reader(path):
        if (system is not None and sysid != system) or not math.isfinite(stamp):
            continue
        if event[0] == "pose":
            if not 0.5 <= math.hypot(*event[1:5]) <= 1.5:
                continue
            event = (*event[:5], *(n if n is not None and math.isfinite(n) else None for n in event[5:8]), event[8])
        if origin is None:
            if event[0] != "pose":
                preceding.setdefault(sysid, {})[event[0]] = (stamp, event)
                continue
            system = sysid
            origin = stamp
            for before, sample in sorted(preceding.get(sysid, {}).values(), key=itemgetter(0)):
                age = max(0.0, stamp - before)
                max_age = 4 if sample[0] == "mode" else 2
                if age <= max_age or (sample[0] == "mode" and path.suffix.lower() == ".ulg"):
                    yield sysid, -age, sample
            preceding.clear()
        elapsed = max(elapsed, stamp - origin)
        yield sysid, elapsed, event
    if origin is None:
        raise ValueError("日志中没有所选飞控可回放的实测姿态。")


class ReplayTimeline:
    def __init__(self, events):
        self.paths = []
        self.poses = []
        self.modes = []
        self.duration = 0.0
        self.system = None
        last_quaternion = -math.inf
        for system, stamp, event in events:
            self.system = system
            self.duration = max(self.duration, stamp)
            if event[0] == "pose":
                if event[8]:
                    last_quaternion = stamp
                elif stamp - last_quaternion < 0.05:
                    continue
                self.poses.append((stamp, event))
            elif event[0] == "mode":
                self.modes.append((stamp, event))
            else:
                self.paths.append((stamp, event))

    def frame(self, previous, target):
        # Paths need all intervening points (including gaps and origin resets).
        # Attitude and mode only need the last recorded sample at the playhead.
        reset = previous < 0 or target < previous
        start = -math.inf if reset else previous
        by_time = itemgetter(0)
        left = bisect_right(self.paths, start, key=by_time)
        right = bisect_right(self.paths, target, key=by_time)
        rows = self.paths[left:right]
        for track in (self.poses, self.modes):
            end = bisect_right(track, target, key=by_time)
            if end and track[end - 1][0] > start:
                rows.append(track[end - 1])
        return reset, rows


def serve_timeline(path, requested_system):
    timeline = ReplayTimeline(replay_events(path, requested_system))
    emit(["open", timeline.system, timeline.duration])
    for command in sys.stdin:
        revision, previous, target = json.loads(command)
        target = min(timeline.duration, max(0.0, target))
        reset, rows = timeline.frame(previous, target)
        emit(["frame", revision, target, reset, rows])


def play(path, requested_system=0):
    started = None
    for sysid, stamp, event in replay_events(path, requested_system):
        if started is None:
            emit(["open", sysid])
            started = time.monotonic()
        delay = started + stamp - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        emit((*event, -stamp * 1000) if event[0] == "position" and stamp < 0 else event)
    emit(["end"])


def main(args):
    try:
        run = serve_timeline if "--indexed" in args[2:] else play
        run(Path(args[0]), int(args[1]) if len(args) > 1 else 0)
    except Exception as error:
        emit(["error", str(error) or type(error).__name__])
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
