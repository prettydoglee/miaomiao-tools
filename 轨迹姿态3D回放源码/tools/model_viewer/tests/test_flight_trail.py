"""Regression checks for NED translation, the live trail tip, and data gaps."""
import sys
import socket
import tempfile
import time
import unittest
from pathlib import Path

from PySide6.QtCore import QObject, QPointF, QSettings, Qt, QUrl
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtQuick import QQuickItem, QQuickWindow
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pymavlink.dialects.v20 import common
from viewer import LocalForward, ModelLogReader, Telemetry, WINDOW
from flight_history import HistoryProvider, MeasurementHistory
from test_history_reference import write_curve_fixture


class FlightTrailTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.settings = tempfile.TemporaryDirectory()
        cls.app.setOrganizationName("ModelViewerTests")
        cls.app.setApplicationName("FlightTrail")
        QSettings.setDefaultFormat(QSettings.Format.IniFormat)
        QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, cls.settings.name)
        qmlRegisterType(ModelLogReader, "QGroundControl.ModelReplay", 1, 0, "ModelLogReader")
        cls.engine = QQmlApplicationEngine()
        cls.engine.load(QUrl.fromLocalFile(str(WINDOW)))
        cls.window = cls.engine.rootObjects()[0]
        cls.trail = cls.window.findChild(QObject, "flightTrail")
        cls.body = cls.window.findChild(QObject, "aircraftBody")

    def setUp(self):
        self.window.resetModel()
        self.window.setProperty("showPosition", True)
        self.window.setProperty("showTrail", True)
        self.window.setProperty("showReference", False)

    def assertVector(self, vector, expected):
        for actual, wanted in zip((vector.x(), vector.y(), vector.z()), expected):
            self.assertAlmostEqual(actual, wanted, delta=0.001)

    def test_model_and_trail_share_a_fixed_origin_and_scale(self):
        self.window.pushPosition(100, -20, -5)
        self.window.pushPosition(101, -18, -8)
        self.assertVector(self.body.property("position"), (310, 465, -155))
        self.assertVector(self.trail.property("tip"), (2, 3, -1))
        self.window.pushPosition(101.01, -18, -8)
        self.assertEqual(self.trail.property("segmentCount"), 1)
        self.assertVector(self.trail.property("tip"), (2, 3, -1.01))
        self.window.setProperty("showTrail", False)
        self.assertFalse(self.trail.property("visible"))
        self.assertVector(self.body.property("position"), (310, 465, -156.55))
        self.window.setProperty("showPosition", False)
        self.assertVector(self.body.property("position"), (0, 0, 0))

    def test_missing_samples_start_a_separate_segment(self):
        self.window.pushPosition(0, 0, 0)
        self.window.pushPosition(1, 0, 0)
        self.window.pushPosition(float("nan"), 0, 0)
        self.window.pushPosition(10, 0, 0)
        self.assertEqual(self.trail.property("segmentCount"), 1)
        self.window.pushPosition(11, 0, 0)
        self.assertEqual(self.trail.property("segmentCount"), 2)
        self.window.setProperty("positionTime", self.window.property("positionTime") - 2500)
        self.window.pushPosition(20, 0, 0)
        self.assertEqual(self.trail.property("segmentCount"), 2)
        self.window.applyPosition(200, -300, 0, True, 0)
        self.assertEqual(self.trail.property("segmentCount"), 0)
        self.assertVector(self.body.property("position"), (0, 0, 0))

    def test_live_model_and_trail_move_together_between_measurements(self):
        self.window.show()
        QTest.qWaitForWindowExposed(self.window)
        self.window.pushPosition(0, 0, 0)
        self.window.setProperty("livePositionBlendMs", 100)
        self.window.setProperty("liveAttitudeBlendMs", 100)
        self.window.pushPosition(0, 1, 0)
        self.window.pushAttitude(0.70710678, 0, 0, 0.70710678, 0, 0, 0, True)
        positions = []
        rotations = []
        for _ in range(16):
            QTest.qWait(10)
            x = self.body.property("position").x()
            self.assertAlmostEqual(x / 155, self.trail.property("tip").x(), places=4)
            positions.append(x)
            rotations.append(self.body.property("rotation").scalar())
        self.assertTrue(any(0 < x < 155 for x in positions))
        self.assertTrue(any(0.708 < w < 0.999 for w in rotations))
        self.assertAlmostEqual(positions[-1], 155)
        self.assertEqual(self.trail.property("segmentCount"), 1)
        self.window.pushPosition(0, 10, 0)
        self.window.resetModel()
        QTest.qWait(130)
        self.assertEqual(self.trail.property("segmentCount"), 0)
        self.assertVector(self.body.property("position"), (0, 0, 0))
        self.window.hide()

    def test_height_readout_model_and_trail_use_local_zero(self):
        grid = self.window.findChild(QObject, "referenceGrid")
        ground = self.window.findChild(QObject, "zeroHeightGround")
        readout = self.window.findChild(QQuickItem, "positionReadout")
        row = readout.childItems()[0]
        height_text = next(item for item in row.childItems()
                           if str(item.property("text")).startswith("Z 上"))

        # Start airborne, climb, descend through zero, then reset the local frame.
        for down, height, offset_up, rebase in [(-2, 2, 0, False), (-3, 3, 1, False),
                                                 (0, 0, -2, False), (1, -1, -3, False),
                                                 (-4, 4, 0, True)]:
            with self.subTest(down=down):
                self.window.applyPosition(0, 0, down, rebase, 0)
                self.assertEqual(height_text.property("text").split(), ["Z", "上", f"{height:.2f}"])
                self.assertAlmostEqual((self.body.property("y") - grid.property("y")) / 155, height)
                self.assertTrue(ground.property("visible"))
                self.assertAlmostEqual(ground.property("scenePosition").y(), grid.property("y"))
                self.assertAlmostEqual(self.trail.property("tip").y(), offset_up)
        self.window.setProperty("showPosition", False)
        self.assertTrue(ground.property("visible"))
        self.assertAlmostEqual(-grid.property("y") / 155, 4)

    def test_ground_with_attitude_only_and_far_above_local_zero(self):
        grid = self.window.findChild(QObject, "referenceGrid")
        ground = self.window.findChild(QObject, "zeroHeightGround")
        self.window.pushAttitude(1, 0, 0, 0, 0, 0, 0, True)
        self.assertTrue(ground.property("visible"))
        self.assertLess(grid.property("y"), 0)
        preview = ground.property("metres")
        self.window.pushPosition(10, 25, -80)
        self.assertAlmostEqual(grid.property("y"), -80 * 155)
        self.assertGreater(ground.property("metres"), preview)

    def test_reference_keeps_common_ned_origin_and_its_own_visibility(self):
        ref = self.window.findChild(QObject, "referenceTrail")
        self.window.applyReference(11, 23, -7, "MPC 参考", "hover")
        self.window.pushPosition(10, 20, -5)
        self.assertFalse(ref.property("visible"))
        self.window.setProperty("showReference", True)
        self.window.setProperty("showTrail", False)
        self.assertTrue(ref.property("visible"))
        self.assertVector(ref.property("tip"), (3, 2, -1))
        self.window.applyReference(12, 23, -7, "MPC 参考", "hover")
        self.window.applyReference(20, 20, -6, "MPC 参考", "new-run")
        self.assertEqual(ref.property("segmentCount"), 1)
        self.assertVector(ref.property("tip"), (0, 1, -10))
        self.window.applyPosition(100, 200, -30, True, 0)
        self.assertFalse(ref.property("hasPoints"))

    def test_click_all_six_readouts_and_open_full_file_while_playing(self):
        live = MeasurementHistory()
        live.pose(10, ("pose", 1,0,0,0, 0.1,0.2,0.3, True))
        live.pose(11, ("pose", 1,0,0,0, 0.4,0.5,0.6, True))
        provider = HistoryProvider(live)
        win = self.window
        win.setProperty("historyProvider", provider)
        win.show()
        QTest.qWaitForWindowExposed(win)
        chart = win.findChild(QQuickWindow, "historyWindow")
        def descendants(item):
            yield item
            for child in item.childItems():
                yield from descendants(child)
        buttons = {c.objectName(): c for c in descendants(win.contentItem()) if c.objectName().startswith("metric")}
        def trace():
            val = chart.property("trace")
            return val.toVariant() if hasattr(val, "toVariant") else val
        try:
            for channel in range(6):
                button = buttons[f"metric{channel}"]
                point = button.mapToScene(QPointF(button.width()/2, button.height()/2))
                QTest.mouseClick(win, Qt.MouseButton.LeftButton, pos=point.toPoint())
                QTest.qWait(25)
                self.assertTrue(chart.isVisible())
                self.assertEqual(chart.property("channel"), channel)
                self.assertEqual(trace()["count"], 2)
                if channel != 5:
                    chart.close()
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "完整曲线.tlog"
                write_curve_fixture(path)
                win.openReplay(QUrl.fromLocalFile(str(path)))
                end = time.monotonic() + 6
                while trace().get("count") != 121 and time.monotonic() < end:
                    QTest.qWait(40)
                self.assertEqual(trace()["duration"], 120)
                self.assertFalse(win.property("replayEnded"))
                win.returnToLive()
                QTest.qWait(300)
                self.assertEqual(trace()["count"], 2)
        finally:
            win.returnToLive()
            chart.close()
            provider.close()
            win.setProperty("historyProvider", None)
            win.hide()

    def test_reference_menu_and_real_udp_input(self):
        win = self.window
        win.show()
        QTest.qWaitForWindowExposed(win)
        def click(item):
            point = item.mapToScene(QPointF(item.width()/2, item.height()/2))
            QTest.mouseClick(item.window(), Qt.MouseButton.LeftButton, pos=point.toPoint())
            QTest.qWait(40)
        with tempfile.TemporaryDirectory() as folder:
            live = Telemetry(win, 1, Path(folder))
            source = LocalForward(0, live)
            try:
                click(win.findChild(QQuickItem, "featuresButton"))
                click(win.findChild(QQuickItem, "showReferenceItem"))
                self.assertTrue(win.property("showReference"))
                tx = common.MAVLink(None, srcSystem=1, srcComponent=1)
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                    for msg in (tx.local_position_ned_encode(0,10,20,-1,0,0,0),
                                tx.position_target_local_ned_encode(10,1,0,10,22,-2,0,0,0,0,0,0,0,0)):
                        sender.sendto(msg.pack(tx), source.socket.getsockname())
                end = time.monotonic() + 2
                while not win.property("referenceSource") and time.monotonic() < end:
                    QTest.qWait(20)
                    source.tick()
                ref = win.findChild(QObject, "referenceTrail")
                self.assertTrue(ref.property("visible"))
                self.assertVector(ref.property("tip"), (2,1,0))
            finally:
                source.close()
                win.setProperty("showReference", False)
                win.hide()

    @classmethod
    def tearDownClass(cls):
        cls.window.close()
        del cls.window, cls.body, cls.trail, cls.engine
        cls.app.processEvents()
        cls.settings.cleanup()


if __name__ == "__main__":
    unittest.main()
