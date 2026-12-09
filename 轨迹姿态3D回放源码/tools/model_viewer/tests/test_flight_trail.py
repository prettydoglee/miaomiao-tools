"""Regression checks for NED translation, the live trail tip, and data gaps."""
import sys
import tempfile
import unittest
from pathlib import Path

from PySide6.QtCore import QObject, QSettings, QUrl
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtQuick import QQuickItem
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from viewer import ModelLogReader, WINDOW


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
        self.assertFalse(ground.property("visible"))

    @classmethod
    def tearDownClass(cls):
        cls.window.close()
        del cls.window, cls.body, cls.trail, cls.engine
        cls.app.processEvents()
        cls.settings.cleanup()


if __name__ == "__main__":
    unittest.main()
