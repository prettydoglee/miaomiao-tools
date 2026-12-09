"""Exercise real wire frames at the live input/recording boundary."""
from pathlib import Path
import sys
import tempfile
import unittest

from pymavlink.dialects.v20 import common

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from flight_recorder import FlightRecorder
from live_telemetry import Telemetry
from replay_log import tlog_events


class Window:
    def __init__(self):
        self.values = {"replay": False}
        self.attitudes = []
        self.positions = []
        self.breaks = 0

    def property(self, name):
        return self.values.get(name)

    def setProperty(self, name, value):
        self.values[name] = value

    def applyAttitude(self, *values):
        self.attitudes.append(values)

    def applyPosition(self, *values):
        self.positions.append(values)

    def breakLiveTrail(self):
        self.breaks += 1


class LiveFlightTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name) / "航段"
        self.window = Window()
        self.live = Telemetry(self.window, 1, self.folder)
        self.addCleanup(self.live.disconnect)
        self.tx = common.MAVLink(None, srcSystem=1, srcComponent=1)
        self.rx = common.MAVLink(None)

    def receive(self, msg, tick):
        frame = self.rx.parse_char(msg.pack(self.tx))
        self.assertIsNotNone(frame)
        self.live.receive(frame, tick)

    def heartbeat(self, armed, tick):
        mode = 129 if armed else 1
        self.receive(self.tx.heartbeat_encode(2, 12, mode, 3 << 16, 4, 3), tick)

    def attitude(self, tick, quat=False):
        ms = int(tick * 1000) % 2**32
        packet = (self.tx.attitude_quaternion_encode(ms, 1, 0, 0, 0, 0, 0, 0) if quat
                  else self.tx.attitude_encode(ms, 0.12, 0, 0, 0, 0, 0))
        self.receive(packet, tick)

    def position(self, tick, north):
        self.receive(self.tx.local_position_ned_encode(int(tick * 1000), north, 2, -3, 0, 0, 0), tick)

    def test_one_ui_update_per_burst_but_file_keeps_every_frame_and_both_edges(self):
        self.heartbeat(False, 0)
        self.attitude(0.2)
        self.heartbeat(True, 1)
        self.heartbeat(True, 1.001)
        for k in range(10):
            t = 1.01 + k / 50
            self.attitude(t, quat=True)
            self.attitude(t + 0.001)
            self.position(t + 0.002, k)
        self.heartbeat(False, 1.5)
        self.heartbeat(False, 1.6)
        self.attitude(1.7, quat=True)
        self.live.present(1.7)
        self.assertEqual((len(self.window.attitudes), len(self.window.positions)), (1, 1))
        self.assertEqual(self.window.positions[0][:3], (9, 2, -3))
        path = self.live.recorder.latest
        self.assertTrue(path.is_file())
        self.assertEqual(self.window.property("lastFlightUrl").toLocalFile(), path.as_posix())
        events = list(tlog_events(path))
        self.assertEqual([e[2][2] for e in events if e[2][0] == "mode"], ["已解锁", "已解锁", "已锁定"])
        self.assertEqual(sum(e[2][0] == "pose" for e in events), 20)
        self.assertEqual(sum(e[2][0] == "position" for e in events), 10)
        self.assertAlmostEqual(events[-1][0] - events[0][0], 0.5, places=4)
        self.assertEqual(list(self.folder.glob("*.part")), [])
        self.assertEqual(FlightRecorder(self.folder, 1).latest, path)
        self.assertIsNone(FlightRecorder(self.folder, 2).latest)

    def test_next_flight_records_during_playback_and_does_not_move_replay_model(self):
        self.heartbeat(False, 0)
        self.heartbeat(True, 1)
        self.attitude(1.1)
        self.heartbeat(False, 2)
        first = self.live.recorder.latest
        self.window.setProperty("replay", True)
        self.heartbeat(True, 3)
        self.attitude(3.2)
        self.position(3.5, 12)
        self.heartbeat(False, 4)
        self.live.present(4)
        self.assertTrue(first.is_file())
        self.assertNotEqual(first, self.live.recorder.latest)
        self.assertEqual(len(list(self.folder.glob("*.tlog"))), 2)
        self.assertEqual((self.window.positions, self.window.attitudes), ([], []))
        self.window.setProperty("replay", False)
        self.live.resume_display()
        self.live.present(4.01)
        self.assertEqual(self.window.positions[0][:3], (12, 2, -3))
        self.assertEqual(self.window.property("armText"), "已锁定")

    def test_missing_heartbeat_foreign_system_and_gcs_cannot_end_flight(self):
        self.heartbeat(True, 1)
        self.attitude(1.1)
        self.tx.srcSystem = 2
        self.heartbeat(False, 2)
        self.tx.srcSystem = 1
        self.tx.srcComponent = 190
        self.heartbeat(False, 3)
        self.tx.srcComponent = 1
        self.receive(self.tx.heartbeat_encode(6, 8, 0, 0, 4, 3), 4)
        self.live.present(8)
        self.assertEqual(self.window.property("armText"), "")
        self.assertIsNone(self.live.recorder.latest)
        self.assertEqual(len(list(self.folder.glob("*.part"))), 1)
        self.heartbeat(False, 9)
        path = self.live.recorder.latest
        self.assertIn("中途接入", path.name)
        self.assertIn("心跳中断", path.name)
        events = list(tlog_events(path))
        self.assertEqual([e[2][0] for e in events], ["mode", "pose", "mode"])
        self.assertAlmostEqual(events[-1][0] - events[0][0], 8, places=4)

    def test_partial_and_no_pose_clips_do_not_replace_last_playable_flight(self):
        self.heartbeat(False, 0)
        self.heartbeat(True, 1)
        self.attitude(1.1)
        self.heartbeat(False, 2)
        good = self.live.recorder.latest
        self.heartbeat(True, 3)
        self.position(3.1, 10)
        self.heartbeat(False, 4)
        self.heartbeat(True, 5)
        self.attitude(5.1)
        self.live.disconnect()
        self.assertEqual(self.live.recorder.latest, good)
        self.assertEqual(FlightRecorder(self.folder, 1).latest, good)
        self.assertEqual(len(list(self.folder.glob("*_无有效姿态.tlog"))), 1)
        self.assertEqual(len(list(self.folder.glob("*_未见上锁.tlog"))), 1)

    def test_sparse_quaternions_do_not_freeze_faster_euler_and_gaps_break_trail(self):
        self.attitude(1.0, quat=True)
        self.attitude(1.01)
        self.live.present(1.02)
        self.assertTrue(self.window.attitudes[-1][7])
        self.attitude(1.10)
        self.live.present(1.11)
        self.assertFalse(self.window.attitudes[-1][7])
        self.position(1.12, 0)
        self.live.present(1.13)
        self.position(1.14, float("nan"))
        self.position(1.15, 5)
        self.live.present(1.16)
        self.assertEqual(self.window.breaks, 1)
        self.assertEqual(self.window.property("livePositionBlendMs"), 0)
        self.assertEqual(self.window.positions[-1][0], 5)

    def test_save_error_does_not_disable_live_display(self):
        self.folder.touch()
        self.heartbeat(True, 1)
        self.attitude(1.1)
        self.live.present(1.1)
        self.assertIn("保存失败", self.window.property("flightStatus"))
        self.assertIsNone(self.live.recorder.latest)
        self.assertEqual(len(self.window.attitudes), 1)


if __name__ == "__main__":
    unittest.main()
