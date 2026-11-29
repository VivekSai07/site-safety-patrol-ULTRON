"""depth_points.object_points: the clean 3D points of one detected object from aligned depth."""

import json
import math
import time
import unittest
from pathlib import Path

import numpy as np

from tests.test_pipeline import CALIBRATION
from tests.test_pipeline_hardening import HEIGHT, ladder_parts, outline, place, scene
from ultron.pipeline.depth_points import (
    FLOOR_BAND,
    PLANE_RAY_WEIGHT,
    DepthPoints,
    camera_to_base,
    edge_pixels,
    floor_height,
    floor_plane,
    load_camera_mount,
    object_points,
)
from ultron.protocol.lidar import Calibration

ROOT = Path(__file__).resolve().parents[1]


def box_of(polygon):
    return [
        min(p[0] for p in polygon),
        min(p[1] for p in polygon),
        max(p[0] for p in polygon),
        max(p[1] for p in polygon),
    ]


class InterfaceTest(unittest.TestCase):
    def test_empty_results_say_why(self):
        depth = np.zeros((480, 640), np.float32)
        self.assertEqual(object_points(depth, None, CALIBRATION).reason, "no outline")
        found = object_points(depth, [400, 300, 600, 700], CALIBRATION)
        self.assertEqual((len(found), found.range, found.reason), (0, None, "no depth"))
        self.assertIsInstance(found, DepthPoints)
        self.assertEqual(found.points.shape, (0, 3))
        far = np.full((480, 640), 14.0, np.float32)
        self.assertEqual(object_points(far, [400, 300, 600, 700], CALIBRATION, floor=None).reason, "too far")

    def test_a_box_works_too_and_says_so(self):
        depth = np.full((480, 640), 6.0, np.float32)
        depth[100:400, 280:360] = 2.0
        found = object_points(depth, [430, 200, 570, 850], CALIBRATION, floor=None)
        self.assertIn("box only", found.reason)
        self.assertAlmostEqual(found.range, 2.0, delta=0.02)

    def test_points_are_in_the_optical_frame_with_weights(self):
        depth = np.full((480, 640), 3.0, np.float32)
        found = object_points(
            depth, [[600, 400], [700, 400], [700, 600], [600, 600]], CALIBRATION, floor=None
        )
        self.assertEqual(found.points.dtype, np.float32)
        self.assertEqual(found.weights.shape, (len(found),))
        self.assertTrue(np.all((found.weights > 0) & (found.weights <= 1)))
        np.testing.assert_allclose(found.points[:, 2], 3.0, atol=1e-5)
        self.assertGreater(found.points[:, 0].min(), 0)  # right of the image centre: +x
        x, y, z = found.points.mean(axis=0)
        self.assertAlmostEqual(x, (0.65 * 640 - CALIBRATION.cx) / CALIBRATION.fx * 3.0, delta=0.02)
        self.assertAlmostEqual(y, (0.5 * 480 - CALIBRATION.cy) / CALIBRATION.fy * 3.0, delta=0.02)

    def test_nearer_points_weigh_more(self):
        depth = np.full((480, 640), 1.5, np.float32)
        depth[:, 320:] = 6.0
        near = object_points(depth, [[100, 100], [400, 100], [400, 900], [100, 900]], CALIBRATION, floor=None)
        far = object_points(depth, [[600, 100], [900, 100], [900, 900], [600, 900]], CALIBRATION, floor=None)
        self.assertGreater(near.weights.mean(), 2 * far.weights.mean())


class CleanPointsTest(unittest.TestCase):
    def test_background_between_rails_and_rungs_is_left_out(self):
        depth = np.full((480, 640), 3.2, np.float32)  # wall 1.2 m behind, inside the ladder's extent
        depth[60:420, 280:284] = 2.0  # rails 4 px wide
        depth[60:420, 356:360] = 2.0
        depth[80:420:25, 280:360] = 2.0  # 1-pixel rungs
        polygon = [[430, 120], [570, 120], [570, 880], [430, 880]]
        found = object_points(depth, polygon, CALIBRATION, floor=None)
        self.assertAlmostEqual(found.range, 2.0, delta=0.02)
        self.assertLess(np.abs(found.points[:, 2] - 2.0).max(), 0.05)
        rung_rows = set(range(80, 420, 25))
        self.assertTrue(rung_rows <= set(found.rows.tolist()))  # 1-pixel structures survive the edge filter

    def test_flying_pixels_between_object_and_background_go(self):
        depth = np.full((480, 640), 5.0, np.float32)
        depth[100:400, 250:300] = 2.0
        depth[100:400, 300] = 3.5  # stereo mixes the edge: neither object nor wall
        depth[100:400, 249] = 3.2
        flying, _ = edge_pixels(np.where(depth > 0, depth, np.nan))
        self.assertTrue(flying[150:350, 300].all() and flying[150:350, 249].all())
        self.assertFalse(flying[150:350, 252:298].any())
        found = object_points(
            depth, [[370, 180], [490, 180], [490, 850], [370, 850]], CALIBRATION, floor=None
        )
        self.assertLess(np.abs(found.points[:, 2] - 2.0).max(), 0.05)

    def test_the_floor_around_a_standing_ladders_feet_is_left_out(self):
        boxes = place(ladder_parts(1.8, standing=True), 3.0, 0.0, 0.0)
        depth = scene(boxes, noise=0.0)
        found = object_points(depth, outline(boxes), CALIBRATION)
        plane = floor_plane(depth, CALIBRATION)
        self.assertIsNotNone(plane)
        self.assertAlmostEqual(found.range, 3.0, delta=0.1)
        heights = floor_height(depth, CALIBRATION, plane, found.rows, found.columns)
        self.assertGreater(heights.min(), FLOOR_BAND)
        self.assertLess(np.abs(found.points[:, 2] - 3.0).max(), 0.1)

    def test_a_smaller_object_in_front_does_not_take_the_range(self):
        depth = np.full((480, 640), 8.0, np.float32)
        depth[50:430, 260:380] = 4.0  # the object
        depth[250:330, 300:330] = 2.0  # something small in front, inside the outline
        found = object_points(
            depth, [[400, 100], [600, 100], [600, 900], [400, 900]], CALIBRATION, floor=None
        )
        self.assertAlmostEqual(found.range, 4.0, delta=0.05)
        self.assertGreater((np.abs(found.points[:, 2] - 4.0) < 0.05).mean(), 0.97)

    def test_the_depth_cameras_range_bias_is_corrected_when_the_calibration_has_one(self):
        import copy

        depth = np.full((480, 640), 5.0, np.float32)
        polygon = [[400, 300], [600, 300], [600, 700], [400, 700]]
        plain = object_points(depth, polygon, CALIBRATION, floor=None)
        biased = copy.copy(CALIBRATION)
        biased.range_bias = 0.002
        corrected = object_points(depth, polygon, biased, floor=None)
        self.assertAlmostEqual(plain.range, 5.0, delta=1e-4)
        self.assertAlmostEqual(corrected.range, 5.0 - 0.002 * 125, delta=1e-3)
        solid = object_points(depth, polygon, biased, kind="fire_extinguisher", floor=None)
        self.assertAlmostEqual(solid.range, 5.0, delta=1e-4)  # only thin kinds are corrected

    def test_a_lying_ladder_comes_from_the_floor_plane_with_low_weights(self):
        boxes = place(ladder_parts(3.0), 3.0, 0.0, math.pi / 2)
        depth = scene(boxes, seed=1)
        found = object_points(depth, outline(boxes), CALIBRATION)
        self.assertTrue(found.lying)
        self.assertIn("floor plane", found.reason)
        self.assertLessEqual(found.weights.max(), 2 * PLANE_RAY_WEIGHT + 1e-6)
        self.assertAlmostEqual(found.range, 3.0, delta=0.25)
        heights = HEIGHT - found.points[:, 1]  # camera level in the synthetic scene: y down
        self.assertLess(np.abs(heights - 0.05).max(), 0.05)

    def test_standing_ladders_are_not_lying(self):
        for ahead in (2.0, 5.0):
            boxes = place(ladder_parts(1.8, standing=True), ahead, 0.0, 0.0)
            found = object_points(scene(boxes, seed=2), outline(boxes), CALIBRATION)
            self.assertFalse(found.lying)
            self.assertAlmostEqual(found.range, ahead, delta=0.1 * ahead)

    def test_fast_enough_for_the_robots_cpu(self):
        depth = np.full((360, 640), 6.0, np.float32)
        depth[40:340, 200:204] = depth[40:340, 300:304] = 3.0
        depth[60:340:20, 200:304] = 3.0
        polygon = [[300, 100], [500, 100], [500, 950], [300, 950]]
        plane = None
        object_points(depth, polygon, CALIBRATION, floor=plane)
        start = time.perf_counter()
        for _ in range(10):
            object_points(depth, polygon, CALIBRATION, floor=plane)
        self.assertLess((time.perf_counter() - start) / 10, 0.05)


class MountTest(unittest.TestCase):
    def test_real_sources_get_the_robots_camera_config_unless_turned_off(self):
        import os
        from unittest import mock

        from ultron.pipeline.depth_points import robot_camera

        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop("ULTRON_CAMERA_CONFIG", None)
            real = robot_camera(Calibration([500, 500, 320, 240], [640, 480]))
            self.assertGreater(real.range_bias, 0.0)
            self.assertEqual(real.mount.shape, (4, 4))
            os.environ["ULTRON_CAMERA_CONFIG"] = "none"
            plain = robot_camera(Calibration([500, 500, 320, 240], [640, 480]))
            self.assertFalse(hasattr(plain, "range_bias"))

    def test_simulated_cameras_never_get_the_real_camera_config(self):
        import os
        import tempfile
        from unittest import mock

        from ultron.protocol import sim

        with tempfile.TemporaryDirectory() as folder, mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop("ULTRON_CAMERA_CONFIG", None)
            (Path(folder) / "sensors").mkdir()
            rig = {
                "camera_info": {
                    "color": {"K": [500, 0, 320, 0, 500, 240, 0, 0, 1], "width": 640, "height": 480}
                }
            }
            (Path(folder) / "sensors" / "rig.json").write_text(json.dumps(rig))
            camera = sim.calibration(folder)
            self.assertFalse(hasattr(camera, "range_bias") or hasattr(camera, "mount"))

    def test_lift_places_depth_points_through_the_mount(self):
        import copy

        from PIL import Image

        from ultron.pipeline.lift import lift
        from ultron.pipeline.types import Detection
        from ultron.protocol.frames import Frame

        depth = np.full((480, 640), 3.0, np.float32)
        seen = Frame(Image.new("RGB", (640, 480)), name="a", pose=(1.0, 2.0, 0.0), depth=depth)
        polygon = [[450, 300], [550, 300], [550, 700], [450, 700]]
        level = lift(seen, Detection("ladder", box_of(polygon), outline=polygon), CALIBRATION)
        mounted = copy.copy(CALIBRATION)
        mount = np.eye(4)
        mount[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]  # optical -> base, level
        mount[:3, 3] = [0.5, 0.2, 0.75]  # 0.5 m ahead of and 0.2 m left of the pose
        mounted.mount = mount
        placed = lift(seen, Detection("ladder", box_of(polygon), outline=polygon), mounted)
        self.assertAlmostEqual(placed.position[0] - level.position[0], 0.5, delta=0.01)
        self.assertAlmostEqual(placed.position[1] - level.position[1], 0.2, delta=0.01)
        self.assertAlmostEqual(level.position[0], 4.0, delta=0.05)

    def test_without_a_mount_the_camera_sits_level_at_the_base(self):
        base = camera_to_base(np.array([[0.5, -0.2, 3.0]]))
        np.testing.assert_allclose(base, [[3.0, -0.5, 0.2]])

    def test_the_measured_mount_loads_and_maps_the_optical_axis_forward(self):
        path = ROOT / "config" / "robot" / "camera_mount.json"
        mount = load_camera_mount(path)
        self.assertEqual(mount.shape, (4, 4))
        np.testing.assert_allclose(mount[:3, :3] @ mount[:3, :3].T, np.eye(3), atol=1e-4)
        ahead = camera_to_base(np.array([[0.0, 0.0, 5.0]]), mount)[0]
        self.assertGreater(ahead[0], 4.5)  # optical axis looks forward
        self.assertLess(abs(ahead[1]), 0.3)
        from ultron.pipeline.depth_points import apply_camera_config

        configured = apply_camera_config(Calibration([500, 500, 320, 240], [640, 480]), path)
        self.assertGreater(configured.range_bias, 0.0)  # real D455 depth is corrected only through the config
        np.testing.assert_allclose(configured.mount, mount)
        height = json.loads(path.read_text())["camera_height_m"]
        self.assertAlmostEqual(mount[2, 3], height, delta=1e-3)
        self.assertTrue(0.3 < height < 1.2)


if __name__ == "__main__":
    unittest.main()
