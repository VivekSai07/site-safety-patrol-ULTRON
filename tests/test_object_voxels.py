"""The 3D object layer: voxel overlap matching, revisit alignment, re-placement after a pose
correction, and the occlusion-checked test of whether a photo shows an object."""

import math
import tempfile
import unittest

import numpy as np

from ultron.pipeline import voxels as v3
from ultron.pipeline.objects import AMBIGUOUS, ObjectMap
from ultron.pipeline.types import Detection, Sighting
from ultron.protocol.lidar import Calibration

CAMERA = Calibration((400.0, 400.0, 320.0, 240.0), (640, 480))


def slab(x0, x1, y0, y1, z0, z1, step=0.05):
    """Points filling a box (metres, map frame), kept off voxel boundaries."""
    g = np.mgrid[x0 : x1 + 1e-9 : step, y0 : y1 + 1e-9 : step, z0 : z1 + 1e-9 : step]
    return np.stack([a.ravel() for a in g], axis=1) + 0.01


def solid(points, pose=(0.0, 0.0, 0.0), stamp=0.0, odom=None):
    keys = np.unique(v3.keys_of(points))
    return v3.Solid(keys, np.ones(len(keys), np.float32), tuple(pose), float(stamp), odom)


def sighting(points, pose=(0.0, 0.0, 0.0), stamp=0.0, track=None, odom=None):
    s = solid(points, pose, stamp, odom)
    middle = v3.centres(s.keys)[:, :2].mean(axis=0)
    return Sighting(
        Detection("ladder", [400, 200, 600, 900], 0.9, track),
        tuple(middle),
        3.0,
        cells=s.cells().tolist(),
        solid=s,
    )


def ladder_a():  # an A-frame's two faces, 1.2 m wide, 2 m tall
    return np.concatenate([slab(5.0, 6.2, 5.0, 5.05, 0.0, 2.0), slab(5.0, 6.2, 5.6, 5.65, 0.0, 2.0)])


def ladder_b():  # an identical A-frame 0.3 m further along y
    return ladder_a() + (0.0, 0.95, 0.0)


class MatcherTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.objects = ObjectMap(self.root.name)

    def tearDown(self):
        self.root.cleanup()

    def test_identical_ladders_a_third_of_a_metre_apart_stay_two_whatever_the_tracker_says(self):
        a = [self.objects.observe(sighting(ladder_a(), stamp=t, track=1), float(t)) for t in range(3)][-1]
        b = [
            self.objects.observe(sighting(ladder_b(), stamp=t, track=2), float(t), exclude={a.id})
            for t in range(3, 6)
        ][-1]
        self.assertNotEqual(a.id, b.id)
        # The tracker swaps ids (it keeps one across neighbours): geometry overrules it.
        again = self.objects.observe(sighting(ladder_b(), stamp=7), 7.0, known=a.id)
        self.assertEqual(again.id, b.id)
        self.assertEqual(self.objects.last_match[0], "3d")
        self.assertEqual(self.objects.get(a.id).sightings, 3)

    def test_the_tracker_carries_a_new_face_of_the_same_object(self):
        first = self.objects.observe(sighting(slab(5.0, 6.2, 5.0, 5.05, 0.0, 2.0)), 0.0)
        # its end face, seen for the first time, touches the front only at a corner
        end = self.objects.observe(sighting(slab(6.15, 6.2, 5.0, 5.65, 0.0, 2.0)), 1.0, known=first.id)
        self.assertEqual(end.id, first.id)

    def test_a_lying_ladder_under_a_standing_one_is_another_object(self):
        standing = self.objects.observe(sighting(slab(5.0, 6.0, 5.0, 5.05, 0.6, 2.0)), 0.0)
        flat = self.objects.observe(sighting(slab(4.5, 6.5, 4.9, 5.3, 0.0, 0.1)), 1.0)
        self.assertNotEqual(standing.id, flat.id)
        # in 2D their floor cells overlap: the old footprint rule would have joined them
        self.assertTrue(
            set(map(tuple, solid(slab(5.0, 6.0, 5.0, 5.05, 0.6, 2.0)).cells().tolist()))
            & set(map(tuple, solid(slab(4.5, 6.5, 4.9, 5.3, 0.0, 0.1)).cells().tolist()))
        )

    def test_two_ladders_seen_apart_and_equally_supported_are_ambiguous(self):
        a = self.objects.observe(sighting(slab(5.0, 6.0, 5.0, 5.05, 0.0, 2.0)), 0.0)
        b = self.objects.observe(sighting(slab(5.0, 6.0, 5.2, 5.25, 0.0, 2.0)), 0.0, exclude={a.id})
        self.objects.seen_together([a.id, b.id])
        between = slab(5.0, 6.0, 5.1, 5.15, 0.0, 2.0)
        self.assertIs(self.objects.find(sighting(between)), AMBIGUOUS)

    def test_voxels_survive_a_restart(self):
        a = self.objects.observe(sighting(ladder_a()), 0.0)
        self.objects.flush()
        again = ObjectMap(self.root.name)
        self.assertEqual(len(again.voxels.get(a.id).counts), len(self.objects.voxels.get(a.id).counts))
        self.assertEqual(again.observe(sighting(ladder_a(), stamp=1.0), 1.0).id, a.id)

    def test_association_is_fast(self):
        import time

        for k in range(8):  # eight ladders around the room, well seen
            for t in range(20):
                self.objects.observe(sighting(ladder_a() + (2.0 * k, 0, 0), stamp=t), float(t), exclude=set())
        took = []
        for t in range(50):
            start = time.perf_counter()
            self.objects.find(sighting(ladder_a() + (6.0, 0, 0), stamp=100 + t))
            took.append(time.perf_counter() - start)
        self.assertLess(float(np.median(took)), 0.005)


class AlignmentTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.objects = ObjectMap(self.root.name)

    def tearDown(self):
        self.root.cleanup()

    def test_a_revisit_after_drift_finds_the_object_seen_long_ago(self):
        body = np.concatenate([slab(5.0, 6.2, 5.0, 5.05, 0.0, 2.0), slab(5.0, 5.05, 5.0, 5.6, 0.0, 2.0)])
        first = [self.objects.observe(sighting(body, stamp=t), float(t)) for t in range(3)][-1]
        drifted = body + (0.4, -0.3, 0.0)  # the pose drifted 0.5 m since
        again = self.objects.observe(sighting(drifted, stamp=200.0), 200.0)
        self.assertEqual(again.id, first.id)
        self.assertEqual(self.objects.last_match[0], "aligned")
        # stored where it lines up, and the next view in the same revisit gets the same correction
        stored = v3.centres(np.fromiter(self.objects.voxels.get(first.id).counts, dtype=np.int64))
        self.assertLess(float(stored[:, 1].min()), 5.05)
        self.assertGreater(float(stored[:, 0].min()), 4.9)
        self.objects.observe(sighting(drifted, stamp=201.0), 201.0)
        self.assertEqual(self.objects.last_match[0], "3d")
        self.assertIsNotNone(self.objects.drift(first.id, 201.0))

    def test_alignment_is_bounded_and_waits_for_a_revisit(self):
        body = slab(5.0, 6.2, 5.0, 5.05, 0.0, 2.0)
        first = self.objects.observe(sighting(body), 0.0)
        far = self.objects.observe(sighting(body + (2.0, 0.0, 0.0), stamp=200.0), 200.0)
        self.assertNotEqual(far.id, first.id)  # beyond the search window: another object
        self.assertEqual(self.objects.observe(sighting(body, stamp=200.5), 200.5).id, first.id)
        # seen a moment ago, a view shifted beyond a voxel is not lined up onto it (at most taken as
        # another face of it, if it fits one object's size)
        self.objects.observe(sighting(body + (0.0, 0.45, 0.0), stamp=201.0), 201.0)
        self.assertNotEqual(self.objects.last_match[0], "aligned")

    def test_align_recovers_the_shift(self):
        body = np.concatenate([slab(5.0, 6.2, 5.0, 5.05, 0.0, 2.0), slab(5.0, 5.05, 5.0, 5.6, 0.0, 2.0)])
        voxels = v3.Voxels()
        s = solid(body)
        voxels.add(v3.Chunk(0.0, s.pose, s.local(), np.ones(len(s.keys), np.int16)))
        score, dx, dy, _ = v3.align(solid(body + (0.3, 0.2, 0.0)), voxels, 1)
        self.assertGreater(score, 0.8)
        self.assertAlmostEqual(dx, -0.3, delta=0.11)
        self.assertAlmostEqual(dy, -0.2, delta=0.11)


class CorrectionTest(unittest.TestCase):
    def test_sightings_are_re_placed_when_past_poses_are_corrected(self):
        with tempfile.TemporaryDirectory() as root:
            objects = ObjectMap(root)
            truth = slab(5.0, 6.2, 5.0, 5.05, 0.0, 2.0)
            # seen from poses that were 0.6 m off in y (as reported then): the object lands off by that
            seen_from = [(2.0, 4.6 + 0.6, 0.0), (2.2, 4.6 + 0.6, 0.0)]
            for t, pose in enumerate(seen_from):
                objects.observe(sighting(truth + (0.0, 0.6, 0.0), pose=pose, stamp=t), float(t))
            [o] = objects.all()
            self.assertGreater(o.position[1], 5.4)
            corrected = v3.PoseTable([(t, (p[0], p[1] - 0.6, p[2])) for t, p in enumerate(seen_from)])
            self.assertEqual(objects.correct_poses(corrected), [o.id])
            o = objects.get(o.id)
            self.assertAlmostEqual(o.position[1], 5.05, delta=0.1)
            centres = v3.centres(np.fromiter(objects.voxels.get(o.id).counts, dtype=np.int64))
            self.assertAlmostEqual(float(centres[:, 1].mean()), 5.05, delta=0.1)
            # a new sighting at the true place is the same object
            self.assertEqual(objects.observe(sighting(truth, stamp=5.0), 5.0).id, o.id)

    def test_pose_table_interpolates_and_refuses_outside(self):
        table = v3.PoseTable([(0.0, (0.0, 0.0, 0.0)), (1.0, (1.0, 0.0, math.pi / 2))])
        x, y, yaw = table(0.5)
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(yaw, math.pi / 4)
        self.assertIsNone(table(2.0))

    def test_a_jump_in_map_odom_re_places_stored_sightings(self):
        """With odometry poses on the frames (the relay sends them), the survey notices SLAM's
        correction and re-places what was seen before it."""
        from ultron.pipeline.survey import Survey

        class Store:
            def emit(self, kind, **data):
                self.last = (kind, data)

            def events(self, limit=None):
                return []

        class Frame:
            pass

        with tempfile.TemporaryDirectory() as root:
            objects = ObjectMap(root)
            truth = slab(5.0, 6.2, 5.0, 5.05, 0.0, 2.0)
            odom = (2.0, 4.6, 0.0)
            # before the correction map == odom + 0.5 m in x (drift); the object was placed 0.5 m off
            objects.observe(sighting(truth + (0.5, 0.0, 0.0), pose=(2.5, 4.6, 0.0), odom=odom), 0.0)
            survey = Survey(None, objects, None, Store())
            frame = Frame()
            frame.pose, frame.odom_pose = (2.5, 4.6, 0.0), odom
            survey.correct(frame)  # first correction seen: remembered
            frame.pose, frame.odom_pose = (3.0, 4.6, 0.0), (3.0, 4.6, 0.0)  # SLAM fixed it: map == odom
            survey.correct(frame)
            [o] = objects.all()
            self.assertAlmostEqual(o.position[0], 5.6, delta=0.1)
            self.assertEqual(survey.store.last[0], "objects_replaced")


class EvidenceTest(unittest.TestCase):
    """A photo shows an object only where its voxels project and the depth agrees with their range."""

    def setUp(self):
        self.keys = np.unique(v3.keys_of(slab(2.9, 3.0, -0.4, 0.4, 0.2, 1.6)))  # a board 3 m ahead
        self.counts = np.ones(len(self.keys))
        frame = type("F", (), {"pose": (0.0, 0.0, 0.0)})()
        self.camera = v3.camera_matrix(frame, None, None, 0.8)  # level, 0.8 m up, looking along +x

    def depth(self, near):
        return np.full((240, 320), near, dtype=np.float32)

    def test_seen_where_the_depth_agrees(self):
        view = v3.visible(self.keys, self.counts, self.camera, CAMERA, self.depth(2.92))
        self.assertTrue(view.member, view)
        x0, y0, x1, y1 = view.box
        self.assertTrue(x0 < 500 < x1 and y0 < 500 < y1, view.box)  # straight ahead, around the middle
        self.assertGreater(x1 - x0, 150)  # 0.8 m wide at 3 m: about 107 of 640 pixels plus margins

    def test_hidden_behind_something_nearer(self):
        view = v3.visible(self.keys, self.counts, self.camera, CAMERA, self.depth(1.5))
        self.assertFalse(view.member)
        self.assertEqual(view.reason, "hidden")

    def test_not_there_when_the_depth_looks_past_it(self):
        view = v3.visible(self.keys, self.counts, self.camera, CAMERA, self.depth(6.0))
        self.assertFalse(view.member)
        self.assertEqual(view.reason, "not seen")

    def test_out_of_view(self):
        frame = type("F", (), {"pose": (0.0, 0.0, math.pi)})()
        behind = v3.camera_matrix(frame, None, None, 0.8)
        self.assertEqual(
            v3.visible(self.keys, self.counts, behind, CAMERA, self.depth(2.92)).reason, "out of view"
        )

    def test_half_hidden_board_gives_the_box_of_the_part_in_view(self):
        depth = self.depth(2.92)
        depth[:, :160] = 1.0  # the left half of the image is a nearer wall
        view = v3.visible(self.keys, self.counts, self.camera, CAMERA, depth)
        self.assertTrue(view.member)
        self.assertGreaterEqual(view.box[0], 490)  # starts where the wall ends (half the image)


class CameraTest(unittest.TestCase):
    def test_floor_plane_sets_height_and_tilt(self):
        frame = type("F", (), {"pose": (1.0, 2.0, 0.0)})()
        pitch = math.radians(10)  # looking down 10 degrees, 0.9 m over the floor
        # floor in the optical frame: y = a x + b z + c with a = 0, b = -tan(pitch), c = 0.9 / cos(pitch)
        matrix = v3.camera_matrix(frame, (0.0, -math.tan(pitch), 0.9 / math.cos(pitch)), None)
        self.assertAlmostEqual(matrix[2, 3], 0.9, places=3)
        ahead = v3.to_map([[0.0, 0.0, 1.0]], matrix)[0]  # a point 1 m along the optical axis
        self.assertAlmostEqual(ahead[2], 0.9 - math.sin(pitch), places=3)
        self.assertAlmostEqual(ahead[0], 1.0 + math.cos(pitch), places=3)

    def test_mount_offset_moves_the_camera_ahead_of_the_base(self):
        frame = type("F", (), {"pose": (0.0, 0.0, math.pi / 2)})()
        mount = np.eye(4)  # T_base_cam as in config/robot/camera_mount.json: optical axes to the level base
        mount[:3, :3] = v3.LINK_TO_OPTICAL
        mount[:3, 3] = (0.34, 0.0, 0.85)
        matrix = v3.camera_matrix(frame, (0.0, -0.2, 2.0), mount)  # the mount wins over a floor plane
        np.testing.assert_allclose(matrix[:3, 3], (0.0, 0.34, 0.85), atol=1e-9)
        np.testing.assert_allclose(v3.to_map([[0, 0, 2.0]], matrix)[0], (0.0, 2.34, 0.85), atol=1e-9)

    def test_a_given_camera_matrix_wins(self):
        frame = type("F", (), {"pose": (0.0, 0.0, 0.0), "camera_matrix": np.eye(4) * 2})()
        np.testing.assert_allclose(v3.camera_matrix(frame, (0, 0, 1), None), np.eye(4) * 2)


class SurveyEvidenceTest(unittest.TestCase):
    """Through the survey: keyframes are kept only from photos that show the object in 3D."""

    def setUp(self):
        try:
            from test_pipeline import CALIBRATION as cal
            from test_pipeline import Rendered, facing, rectangle, rendered
        except ImportError:
            from tests.test_pipeline import CALIBRATION as cal
            from tests.test_pipeline import Rendered, facing, rectangle, rendered
        from ultron.pipeline.keyframes import KeyframeStore
        from ultron.pipeline.survey import Survey
        from ultron.protocol.store import Store

        self.helpers = (cal, facing, rectangle, rendered)
        self.root = tempfile.TemporaryDirectory()
        self.objects, self.keyframes = ObjectMap(self.root.name), KeyframeStore(self.root.name)
        self.survey = Survey(Rendered(), self.objects, self.keyframes, Store(self.root.name), cal, interval=0)

    def tearDown(self):
        self.root.cleanup()

    def test_a_photo_with_the_object_hidden_is_not_its_evidence(self):
        cal, facing, rectangle, rendered = self.helpers
        ladder = rectangle(5.0, 5.0, 0.3, 1.0)
        for stamp in range(3):
            self.survey.feed(rendered("a", facing((5.0, 5.0), 0, 3.0), [ladder], float(stamp)))
        [found] = self.objects.all()
        kept = self.keyframes.for_object(found.id)
        # the detector's box stays the photo's box by default (it fits the ladder better, measured)
        self.assertTrue(kept and all(k.camera and k.depth and k.detected is None for k in kept))
        clear = rendered("clear", facing((5.0, 5.0), 0, 3.0), [ladder], 10.0)
        self.assertIsInstance(self.survey.evidence(clear, found), dict)
        # a board between the camera and the ladder: the ladder's voxels are behind something nearer
        board = rectangle(6.5, 5.0, 0.1, 2.0)
        hidden = rendered("hidden", facing((5.0, 5.0), 0, 3.0), [ladder, board], 11.0)
        self.assertIs(self.survey.evidence(hidden, found), False)
        # looking the other way: not in view
        away = rendered("away", (8.0, 5.0, 0.0), [ladder], 12.0)
        self.assertIs(self.survey.evidence(away, found), False)

    def test_kept_photos_are_checked_again_after_the_object_changes(self):
        cal, facing, rectangle, rendered = self.helpers
        ladder = rectangle(5.0, 5.0, 0.3, 1.0)
        for stamp in range(3):
            self.survey.feed(rendered("a", facing((5.0, 5.0), 0, 3.0), [ladder], float(stamp)))
        [found] = self.objects.all()
        [first, *_] = self.keyframes.for_object(found.id)
        np.save(
            self.keyframes.root / first.depth, np.full((240, 320), 1.0, dtype=np.float16)
        )  # now shows a wall
        self.assertIn(first.id, self.survey.recheck_evidence())
        self.assertNotIn(first.id, [k.id for k in self.keyframes.for_object(found.id)])

    def test_project_boxes_puts_the_voxels_box_on_the_photo(self):
        cal, facing, rectangle, rendered = self.helpers
        self.survey.project_boxes = True
        ladder = rectangle(5.0, 5.0, 0.3, 1.0)
        for stamp in range(3):
            self.survey.feed(rendered("a", facing((5.0, 5.0), 0, 3.0), [ladder], float(stamp)))
        [found] = self.objects.all()
        kept = self.keyframes.for_object(found.id)
        self.assertTrue(kept and all(k.detected and k.box for k in kept))


class SwitchTest(unittest.TestCase):
    def test_objects_2d_keeps_the_footprint_matching(self):
        try:
            from test_pipeline import CALIBRATION as cal
            from test_pipeline import Rendered, facing, rectangle, rendered
        except ImportError:
            from tests.test_pipeline import CALIBRATION as cal
            from tests.test_pipeline import Rendered, facing, rectangle, rendered
        from ultron.pipeline.keyframes import KeyframeStore
        from ultron.pipeline.survey import Survey
        from ultron.protocol.store import Store

        with tempfile.TemporaryDirectory() as root:
            objects = ObjectMap(root)
            survey = Survey(
                Rendered(), objects, KeyframeStore(root), Store(root), cal, interval=0, voxels=False
            )
            for stamp in range(3):
                survey.feed(
                    rendered("a", facing((5.0, 5.0), 0, 3.0), [rectangle(5.0, 5.0, 0.3, 1.0)], float(stamp))
                )
            [found] = objects.all()
            self.assertEqual(found.sightings, 3)
            self.assertIsNone(objects.voxels.get(found.id))


if __name__ == "__main__":
    unittest.main()
