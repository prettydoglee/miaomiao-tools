import math
from pathlib import Path
import struct
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace

from pymavlink.dialects.v20 import common

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from flight_history import MeasurementHistory, read_history
from live_telemetry import Telemetry
from replay_log import mav_event, tlog_events
from ros_attitude import mpc_reference


def pose(yaw=0, p=0):
    angle = math.radians(yaw)/2
    return ("pose", math.cos(angle), 0, 0, math.sin(angle), p, 0, 0, True)


class HistoryAndReferenceTest(unittest.TestCase):
    def test_whole_range_preserves_rate_spike_and_native_samples(self):
        history = MeasurementHistory()
        for k in range(9000):
            history.pose(300 + k/100, pose(p=2 if k == 4545 else 0))
        frame = history.plot(3, 160)
        self.assertEqual(frame["count"], 9000)
        self.assertAlmostEqual(frame["duration"], 89.99)
        self.assertAlmostEqual(frame["maximum"], math.degrees(2))
        self.assertIn(frame["maximum"], frame["lines"][0][1::2])
        self.assertLess(len(frame["lines"][0]), 1000)
        self.assertAlmostEqual(history.nearest(3, 45.45)["y"], math.degrees(2))

    def test_heading_wrap_and_missing_samples_leave_gaps(self):
        history = MeasurementHistory()
        for t, yaw in [(20, 358), (20.1, 359), (20.2, 1), (20.3, 2), (27, 3)]:
            history.pose(t, pose(yaw))
        history.pose(27.1, ("pose", 2**-0.5, 0, 2**-0.5, 0, None, None, None, True))
        frame = history.plot(2, 160)
        self.assertEqual([len(line)//2 for line in frame["lines"]], [2, 2, 1])
        self.assertEqual(history.nearest(2, 3), {})
        self.assertAlmostEqual(history.plot(1, 160)["maximum"], 90, places=4)

    def test_real_reference_schemas_and_coordinate_mask(self):
        p = SimpleNamespace(n=17, e=-22, d=-5)
        msg = SimpleNamespace(mode="OFFBOARD", task="forward_stop", ref=SimpleNamespace(pos=p))
        self.assertEqual(mpc_reference(msg), (17, -22, -5, "forward_stop"))
        msg.mode = "STABILIZED"
        self.assertEqual(mpc_reference(msg)[:3], (None,)*3)
        msg.id = SimpleNamespace(ref_valid=False, sent_run="abc", task="hover")
        self.assertEqual(mpc_reference(msg)[:3], (None,)*3)
        msg.id.ref_valid = True
        self.assertEqual(mpc_reference(msg), (17, -22, -5, "abc/hover"))
        tx = common.MAVLink(None, srcSystem=3, srcComponent=1)
        for coordinate, mask, valid in [(1, 0, True), (1, 4, False), (8, 0, False)]:
            frame = tx.position_target_local_ned_encode(1, coordinate, mask, 17, -22, -5, 0,0,0,0,0,0,0,0)
            frame.pack(tx)
            result = mav_event(frame)
            self.assertEqual(result[1:4], (17, -22, -5) if valid else (None,)*3)
            self.assertEqual(result[4], "飞控位置目标")

    def test_local_mpc_points_survive_recording_and_replay(self):
        class TargetWindow:
            def setProperty(self, *_): pass
            def property(self, _): return False
        tx = common.MAVLink(None, srcSystem=9, srcComponent=1)
        def packed(msg):
            msg.pack(tx)
            return msg
        heartbeat = lambda armed: packed(tx.heartbeat_encode(2, 12, 129 if armed else 1, 0, 4, 3))
        with tempfile.TemporaryDirectory() as folder:
            live = Telemetry(TargetWindow(), 9, Path(folder))
            live.receive(heartbeat(False))
            live.receive(heartbeat(True))
            live.receive(packed(tx.attitude_encode(100,0,0,0,0,0,0)))
            live.receive_mpc(8, 100000, 999, 999, 999, "wrong plane")
            live.receive_mpc(9, 100000, 4, 5, -6, "hover")
            live.receive_mpc(9, 110000, 7, 8, -9, "next")
            live.receive(heartbeat(False))
            refs = [e for _, s, e in tlog_events(live.recorder.latest) if e[0] == "reference" and s == 9]
            self.assertEqual([e[1:4] for e in refs], [(4,5,-6), (None,)*3, (7,8,-9)])
            self.assertTrue(all(e[4] == "MPC 参考" for e in refs))


def write_curve_fixture(path):
    tx = common.MAVLink(None, srcSystem=5, srcComponent=1)
    with path.open("wb") as stream:
        for k in range(121):
            frame = tx.attitude_encode(k*1000, 0.1, 0.2, 0.3, k/100, 1.0, -1.0)
            stream.write(struct.pack(">Q", (1700000000+k)*1000000) + frame.pack(tx))


class WholeLogTest(unittest.TestCase):
    def test_reader_opens_future_samples_without_playback_delay(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "测试.tlog"
            write_curve_fixture(path)
            data = read_history(path, 5, threading.Event())
            self.assertEqual(data.plot(0, 200)["duration"], 120)
            self.assertAlmostEqual(data.nearest(3, 120)["y"], math.degrees(1.2), places=4)
