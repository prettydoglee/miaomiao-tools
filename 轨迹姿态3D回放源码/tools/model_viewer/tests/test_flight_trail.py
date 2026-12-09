"""Regression checks for NED translation, the live trail tip, and data gaps."""
import sys
import math
import socket
import struct
import tempfile
import time
import unittest
from pathlib import Path

from PySide6.QtCore import QObject, QPoint, QPointF, QSettings, Qt, QUrl
from PySide6.QtGui import QImage, QVector3D
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtQuick import QQuickItem, QQuickWindow
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pymavlink.dialects.v20 import common
from viewer import LocalForward, ModelLogReader, Telemetry, WINDOW
from flight_history import HistoryProvider, MeasurementHistory
from replay_log import ReplayTimeline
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

    def test_crossbar_midpoint_stays_on_trail_and_imu_rotates_about_it(self):
        win = self.window
        geometry = win.findChild(QObject, "aircraftGeometry")
        scene = win.findChild(QQuickItem, "aircraftScene")
        # Measured directly on the outer cylindrical surface in the baked mesh.
        midpoint = QVector3D(.00005, -9.66242, -9.68747)
        imu = scene.property("imuOffset")
        self.assertVector(imu, (0, 23.25, 46.5))
        win.pushPosition(5, 12, -3)
        win.pushPosition(7, 15, -4)
        s = math.sqrt(.5)
        for quaternion, expected_imu in [((1, 0, 0, 0), (0, 23.25, 46.5)),
                                           ((s, 0, 0, s), (-46.5, 23.25, 0)),
                                           ((s, 0, s, 0), (0, -46.5, 23.25))]:
            win.pushAttitude(*quaternion, 0, 0, 0, True)
            cg = geometry.mapPositionToScene(midpoint)
            self.assertVector(cg, (465, 155, -310))
            self.assertLess((cg - self.trail.property("tip") * 155).length(), .001)
            self.assertVector(self.body.mapPositionToScene(imu) - cg, expected_imu)

    def test_ground_dialog_moves_only_the_plane_with_and_without_positions(self):
        win = self.window
        grid = win.findChild(QObject, "referenceGrid")
        ground_input = win.findChild(QQuickItem, "groundHeightInput")
        options = win.findChild(QObject, "sceneOptions")
        def click(name):
            item = win.findChild(QQuickItem, name)
            pos = item.mapToScene(QPointF(item.width()/2, item.height()/2)).toPoint()
            QTest.mouseClick(item.window(), Qt.MouseButton.LeftButton, pos=pos)
            QTest.qWait(40)
        win.show()
        QTest.qWaitForWindowExposed(win)
        try:
            initial_y = grid.property("y")
            click("featuresButton")
            click("groundOptionsItem")
            self.assertTrue(options.property("visible"))
            ground_input.setProperty("text", "-0.35")
            click("applySceneOptions")
            self.assertFalse(options.property("visible"))
            self.assertAlmostEqual(grid.property("y"), initial_y - .35*155, places=4)
            win.pushPosition(1, 5, -2)
            win.pushPosition(2, 6, -3)
            for show_position in (True, False):
                win.setProperty("showPosition", show_position)
                win.setProperty("groundHeight", .40)
                self.assertAlmostEqual((self.body.property("y") - grid.property("y"))/155, 2.60, places=5)
                self.assertVector(win.property("localNeu"), (2, 6, 3))
                self.assertVector(self.trail.property("tip"), (1, 1, -1))
            click("featuresButton")
            click("showMountsItem")
            QTest.qWait(70)
            self.assertTrue(win.property("showMounts"))
            def collect(item):
                yield item
                for child in item.childItems():
                    yield from collect(child)
            markers = [i for i in collect(win.contentItem()) if i.objectName() in ("cgMarker", "imuMarker")]
            self.assertEqual(len(markers), 2)
            self.assertTrue(all(i.isVisible() for i in markers))
        finally:
            win.setProperty("groundHeight", 0)
            win.setProperty("showMounts", False)
            win.hide()

    def test_replay_ghosts_follow_paused_seeks_and_appear_in_export(self):
        import numpy as np
        win = self.window
        playback = win.findChild(QObject, "logPlayback")
        scene = win.findChild(QQuickItem, "aircraftScene")
        def until(predicate):
            deadline = time.monotonic() + 10
            while not predicate() and time.monotonic() < deadline:
                QTest.qWait(20)
            self.assertTrue(predicate())
        def frames():
            return scene.property("ghostFrames").toVariant()
        def export(path):
            win.saveScenePng(QUrl.fromLocalFile(str(path)))
            until(lambda: path.exists() and not scene.property("exporting"))
            img = QImage(str(path)).convertToFormat(QImage.Format.Format_RGB32)
            self.assertAlmostEqual(img.width(), 2560, delta=win.devicePixelRatio())
            self.assertGreater(img.height(), 500)
            return np.frombuffer(img.constBits(), dtype=np.uint8).reshape(img.height(), img.width(), 4).copy()
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "重影航段.tlog"
            tx = common.MAVLink(None, srcSystem=1, srcComponent=1)
            with log.open("wb") as stream:
                for k in range(21):
                    for msg in (tx.attitude_encode(k*100, 0, 0, k*.03, 0, 0, 0),
                                tx.local_position_ned_encode(k*100, k*.1, k*.05, -1, 0, 0, 0)):
                        stream.write(struct.pack(">Q", 1700000000000000+k*100000) + msg.pack(tx))
            win.show()
            QTest.qWaitForWindowExposed(win)
            try:
                win.openReplay(QUrl.fromLocalFile(str(log)))
                until(lambda: playback.property("seekable") and playback.property("hasFrame"))
                playback.setPlaying(False)
                playback.seek(1.7)
                until(lambda: playback.property("position") == 1.7)
                options = win.findChild(QObject, "sceneOptions")
                options.editGhosts()
                win.findChild(QQuickItem, "enableGhosts").setProperty("checked", True)
                win.findChild(QQuickItem, "ghostIntervalInput").setProperty("text", "0.4")
                win.findChild(QQuickItem, "ghostCountInput").setProperty("value", 3)
                options.accept()
                until(lambda: len(frames()) == 3)
                self.assertAlmostEqual(frames()[-1][0], 1.6)
                self.assertFalse(playback.property("playing"))
                scene.setProperty("overview", True)
                scene.setView(40, 40)
                QTest.qWait(120)
                with_ghosts = export(Path(folder) / "有重影 1.png")
                win.setProperty("showGhosts", False)
                until(lambda: len(frames()) == 0 and not playback.property("waiting"))
                QTest.qWait(120)
                without = export(Path(folder) / "无重影 2.png")
                diff = np.abs(with_ghosts[:,:,:3].astype(np.int16) - without[:,:,:3])
                self.assertGreater(np.count_nonzero(diff.max(axis=2) > 16), 500)
                win.setProperty("showGhosts", True)
                playback.seek(.51)
                until(lambda: playback.property("position") == .51 and len(frames()) == 2)
                self.assertAlmostEqual(frames()[-1][0], .4)
                self.assertLess(frames()[-1][1], .6)
            finally:
                win.returnToLive()
                win.setProperty("showGhosts", False)
                win.setProperty("ghostIntervalMs", 500)
                win.setProperty("ghostCount", 8)
                scene.setProperty("overview", False)
                scene.setView(138, 26)
                win.hide()

    def test_ghost_samples_skip_missing_data_and_coordinate_resets(self):
        def pose(t): return (1, t, ("pose", 1.1, 0, 0, 0, 0, 0, 0, True))
        def pos(t, north, reset=False): return (1, t, ("position", north, north, north, reset))
        timeline = ReplayTimeline([pos(0, 0), pose(0), pos(.2, None), pose(.4),
                                   pos(.6, 6), pose(.8), pos(.8, 8), pos(.93, 93, True),
                                   pose(1.2), pos(1.2, 12), pos(1.9, 19)])
        key, rows = timeline.ghost_frames(.91, 100, 24)
        sample_times = [round(row[0], 2) for row in rows]
        self.assertEqual(sample_times, [0, .6, .8])
        self.assertTrue(all(row[4] == 1 for row in rows))
        self.assertEqual(timeline.ghost_frames(.92, 100, 24, key), (key, None))
        self.assertEqual(timeline.ghost_frames(1.18, 100, 24)[1], [])
        self.assertEqual([r[1] for r in timeline.ghost_frames(1.99, 100, 24)[1]], [12])
        self.assertEqual(timeline.ghost_frames(1.99, 100, 2)[1], [])

    def test_mouse_wheel_continues_zooming_in_follow_and_overview(self):
        win = self.window
        scene = win.findChild(QQuickItem, "aircraftScene")
        view = win.findChild(QQuickItem, "aircraftViewport")
        win.pushPosition(0, 0, -2)
        win.pushPosition(3, 5, -3)
        win.show()
        QTest.qWaitForWindowExposed(win)
        cursor = scene.mapToScene(QPointF(scene.width()/2, scene.height()/2))

        def wheel(steps):
            for _ in range(abs(steps)):
                QTest.wheelEvent(win, cursor, QPoint(0, 120 if steps > 0 else -120))
            QTest.qWait(40)

        def span():
            center = scene.property("cameraFocus")
            return (view.mapFrom3DScene(center + QVector3D(10, 0, 0)).x()
                    - view.mapFrom3DScene(center).x())

        try:
            for overview in (False, True):
                with self.subTest(overview=overview):
                    scene.setProperty("overview", overview)
                    scene.setView(0, 90)
                    QTest.qWait(40)
                    initial = span()
                    wheel(20)
                    close = span()
                    self.assertGreater(close, initial * 9)
                    wheel(6)
                    self.assertGreater(span(), close * 1.8)
                    self.assertGreater(scene.property("cameraDistance"), scene.property("modelRadius"))
                    wheel(-46)
                    distant = span()
                    self.assertLess(distant, initial / 9)
                    wheel(-6)
                    self.assertLess(span(), distant / 1.8)
                    wheel(26)
                    self.assertAlmostEqual(span(), initial, delta=initial * .01)
                    QTest.wheelEvent(win, cursor, QPoint(), QPoint(0, 60))
                    QTest.qWait(40)
                    self.assertGreater(span(), initial * 1.2)
        finally:
            scene.setProperty("overview", False)
            scene.setView(138, 26)
            win.hide()

    def test_middle_drag_moves_the_view_in_screen_pixels_without_moving_the_aircraft(self):
        win = self.window
        scene = win.findChild(QQuickItem, "aircraftScene")
        view = win.findChild(QQuickItem, "aircraftViewport")
        win.pushPosition(0, 0, -2)
        win.pushPosition(3, 5, -3)
        body_position = self.body.property("position")
        trail_tip = self.trail.property("tip")
        win.show()
        QTest.qWaitForWindowExposed(win)
        start = scene.mapToScene(QPointF(scene.width()/2, scene.height()/2)).toPoint()
        drag = QPoint(72, -36)

        def drag_with(button):
            QTest.mousePress(win, button, pos=start)
            QTest.mouseMove(win, start + drag, 15)
            QTest.mouseRelease(win, button, pos=start + drag)
            QTest.qWait(40)

        try:
            for overview, az, el, zoom in ((False, 138, 26, 0), (False, 0, 90, 2), (True, 90, 0, -2)):
                with self.subTest(overview=overview, azimuth=az, elevation=el):
                    scene.setProperty("overview", overview)
                    scene.setView(az, el)
                    scene.zoomBy(zoom)
                    QTest.qWait(40)
                    point = scene.property("cameraFocus")
                    before = view.mapFrom3DScene(point)
                    drag_with(Qt.MouseButton.MiddleButton)
                    after = view.mapFrom3DScene(point)
                    self.assertAlmostEqual(after.x() - before.x(), drag.x(), delta=.7)
                    self.assertAlmostEqual(after.y() - before.y(), drag.y(), delta=.7)
                    self.assertEqual((scene.property("azimuth"), scene.property("elevation")), (az, el))
                    self.assertEqual(self.body.property("position"), body_position)
                    self.assertEqual(self.trail.property("tip"), trail_tip)
                    pan = scene.property("panOffset")
                    drag_with(Qt.MouseButton.LeftButton)
                    self.assertEqual(scene.property("panOffset"), pan)
                    self.assertNotEqual(scene.property("azimuth"), az)

            toggle = win.findChild(QQuickItem, "trailOverview")
            pos = toggle.mapToScene(QPointF(toggle.width()/2, toggle.height()/2)).toPoint()
            QTest.mouseClick(win, Qt.MouseButton.LeftButton, pos=pos)
            self.assertFalse(scene.property("overview"))
            self.assertEqual(scene.property("panOffset"), QVector3D())
            self.assertEqual(scene.property("distance"), scene.property("defaultDistance"))
            drag_with(Qt.MouseButton.MiddleButton)
            offset = scene.property("panOffset")
            win.pushPosition(15, 20, -3)
            self.assertEqual(scene.property("panOffset"), offset)
            scene.setView(138, 26)
            self.assertEqual(scene.property("panOffset"), QVector3D())
        finally:
            scene.setProperty("overview", False)
            scene.setView(138, 26)
            win.hide()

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

    def test_mouse_scrub_restores_pose_paths_and_playback_state(self):
        win = self.window
        controller = win.findChild(QObject, "logPlayback")
        slider = win.findChild(QQuickItem, "replaySlider")
        toggle = win.findChild(QQuickItem, "playPause")
        readout = win.findChild(QQuickItem, "replayTime")
        reference = win.findChild(QObject, "referenceTrail")

        def until(predicate):
            deadline = time.monotonic() + 8
            while not predicate() and time.monotonic() < deadline:
                QTest.qWait(15)
            self.assertTrue(predicate())

        def at(item, fraction):
            return item.mapToScene(QPointF(item.width() * fraction, item.height()/2)).toPoint()

        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "已存航段.tlog"
            tx = common.MAVLink(None, srcSystem=7, srcComponent=1)
            with log.open("wb") as stream:
                for k in range(21):
                    samples = [
                        tx.attitude_encode(k*1000, 0, 0, math.radians(k), k/10, 0, 0),
                        tx.heartbeat_encode(2, 12, 129, (6 if k >= 8 else 3) << 16, 4, 3),
                        tx.local_position_ned_encode(k*1000, k, 2*k, -5-k, 0, 0, 0),
                    ]
                    if k >= 4:
                        samples.append(tx.position_target_local_ned_encode(
                            k*1000, 1, 0, k+1, k+2, -8, 0,0,0,0,0,0,0,0))
                    for message in samples:
                        stream.write(struct.pack(">Q", (1700000000+k)*1000000) + message.pack(tx))

            win.show()
            QTest.qWaitForWindowExposed(win)
            try:
                self.assertFalse(slider.isVisible())
                win.openReplay(QUrl.fromLocalFile(str(log)))
                until(lambda: slider.isVisible() and controller.property("position") > 0)
                self.assertEqual(slider.property("to"), 20)
                QTest.mouseClick(win, Qt.MouseButton.LeftButton, pos=at(toggle, .5))
                self.assertFalse(controller.property("playing"))
                QTest.mousePress(win, Qt.MouseButton.LeftButton, pos=at(slider, .03))
                QTest.mouseMove(win, at(slider, .72), 20)
                preview = slider.property("value")
                self.assertGreater(preview, 12)
                self.assertTrue(readout.property("text").endswith(" / 00:20.0"))
                QTest.mouseRelease(win, Qt.MouseButton.LeftButton, pos=at(slider, .72))
                until(lambda: controller.property("position") == preview)
                k = int(preview)
                self.assertAlmostEqual(win.property("heading"), k, places=4)
                self.assertVector(self.trail.property("tip"), (2*k, k, -k))
                self.assertVector(reference.property("tip"), (k+2, 3, -k-1))
                self.assertEqual(win.property("shownMode"), "OFFBOARD")
                QTest.qWait(150)
                self.assertEqual(controller.property("position"), preview)

                QTest.mouseClick(win, Qt.MouseButton.LeftButton, pos=at(slider, .1))
                until(lambda: controller.property("position") < 3)
                k = int(controller.property("position"))
                self.assertEqual(self.trail.property("segmentCount"), k)
                self.assertFalse(reference.property("hasPoints"))
                self.assertEqual(win.property("shownMode"), "POSCTL")
                self.assertAlmostEqual(win.property("heading"), k, places=4)
                slider.forceActiveFocus()
                QTest.keyClick(win, Qt.Key.Key_End)
                until(lambda: win.property("replayEnded"))
                self.assertEqual(readout.property("text"), "00:20.0 / 00:20.0")
                self.assertAlmostEqual(win.property("heading"), 20, places=4)
                QTest.keyClick(win, Qt.Key.Key_Home)
                until(lambda: controller.property("position") == 0)
                self.assertFalse(controller.property("playing"))
                self.assertEqual(self.trail.property("segmentCount"), 0)

                QTest.mouseClick(win, Qt.MouseButton.LeftButton, pos=at(toggle, .5))
                until(lambda: controller.property("position") > 0)
                QTest.mouseClick(win, Qt.MouseButton.LeftButton, pos=at(slider, .55))
                until(lambda: controller.property("position") > 10)
                after = controller.property("position")
                until(lambda: controller.property("position") > after + .05)
                controller.setPlaying(False)
                for t in (18.1, 4.5, 9.1, 2.25):
                    controller.seek(t)
                until(lambda: controller.property("position") == 2.25)
                self.assertAlmostEqual(win.property("heading"), 2, places=4)
                self.assertEqual(self.trail.property("segmentCount"), 2)
            finally:
                win.returnToLive()
                win.hide()
            self.assertFalse(slider.isVisible())

    @classmethod
    def tearDownClass(cls):
        cls.window.close()
        del cls.window, cls.body, cls.trail, cls.engine
        cls.app.processEvents()
        cls.settings.cleanup()


if __name__ == "__main__":
    unittest.main()
