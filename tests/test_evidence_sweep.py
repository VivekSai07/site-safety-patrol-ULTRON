import hashlib
import importlib.util
import json
import math
import os
import tempfile
import time
import unittest
import zipfile
from pathlib import Path

from ultron.evidence_selection import select_evidence
from ultron.evidence_store import EvidenceWriter, package_bounded, package_selected
from ultron.sim_posture import SimulatedPosture
from ultron.sweep_contract import SweepBudget, SweepConfig, SweepStopped, pitch_stations


def candidate(name, covers, size=10, asset="LAD-1", digest=None):
    return dict(
        image_id=name,
        asset_id=asset,
        covers=covers,
        bytes=size,
        sha256=digest or hashlib.sha256(name.encode()).hexdigest(),
        quality_accepted=True,
    )


class SweepContractTests(unittest.TestCase):
    def test_fov_increases_station_count_and_never_breaks_pitch_limit(self):
        config = SweepConfig()
        wide = pitch_stations(0, 2.75, 0.78, 1.75, 75, 12.7, config)
        narrow = pitch_stations(0, 2.75, 0.78, 1.75, 40, 12.7, config)
        self.assertLess(len(wide), len(narrow))
        self.assertTrue(all(abs(p) <= config.pitch_limit_deg for p in narrow))
        with self.assertRaises(SweepStopped):
            pitch_stations(0, 10, 0.78, 0.1, 10, 12.7, config)

    def test_guards_do_not_reset_and_deadline_uses_wall_time(self):
        now = [0.0]
        budget = SweepBudget(SweepConfig(max_frames=1, deadline_s=2), clock=lambda: now[0])
        budget.frame()
        with self.assertRaisesRegex(SweepStopped, "FRAME_BUDGET"):
            budget.frame()
        budget.visit(("a", 1))
        with self.assertRaisesRegex(SweepStopped, "REPEATED_CAPTURE_STATION"):
            budget.visit(("a", 1))
        budget.recovery()
        with self.assertRaisesRegex(SweepStopped, "RECOVERY_BUDGET"):
            budget.recovery()
        now[0] = 2
        with self.assertRaisesRegex(SweepStopped, "LADDER_DEADLINE"):
            budget.check()

    def test_invalid_configuration_rejected(self):
        for values in (
            {"deadline_s": float("nan")},
            {"max_frames": 301},
            {"max_recovery": 2},
            {"burst": 0},
            {"pitch_limit_deg": 90},
            {"pitch_step_deg": 4},
            {"pitch_interval_s": 0.01},
        ):
            with self.assertRaises(ValueError):
                SweepConfig(**values)


class SimulatedPostureTests(unittest.TestCase):
    def test_radians_are_interpolated_with_fixed_base_and_neutral_return(self):
        from types import SimpleNamespace

        sim = SimpleNamespace(pose=[1, 2, 0.5], body_pitch_deg=0.0, motion_speed=0.0, t=0.0)
        samples = []

        def place(pose, *, pitch_deg, update_viewer):
            samples.append((list(pose), pitch_deg, update_viewer))
            sim.body_pitch_deg = pitch_deg

        sim.place = place
        config = SweepConfig(pitch_limit_deg=10.0, pitch_step_deg=2.0, pitch_interval_s=0.2)
        controller = SimulatedPosture(sim, config, SweepBudget(config))
        controller.euler(0.0, math.radians(-5), 0.0)
        self.assertEqual(len(samples), 3)
        self.assertAlmostEqual(sim.body_pitch_deg, -5.0)
        self.assertTrue(all(pose == [1, 2, 0.5] for pose, _, _ in samples))
        self.assertAlmostEqual(sim.t, 0.6)
        controller.euler(0.0, 0.0, 0.0, cleanup=True)
        self.assertAlmostEqual(sim.body_pitch_deg, 0.0)
        self.assertTrue(all(not sample[2] for sample in samples[3:]))

    def test_rejects_moving_invalid_and_out_of_envelope_commands(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        sim = SimpleNamespace(pose=[0, 0, 0], body_pitch_deg=0.0, motion_speed=1.0, t=0.0, place=Mock())
        config = SweepConfig(pitch_limit_deg=10.0)
        controller = SimulatedPosture(sim, config, SweepBudget(config))
        with self.assertRaisesRegex(RuntimeError, "moving"):
            controller.euler(0.0, 0.0, 0.0)
        sim.motion_speed = 0.0
        for angles in ((1.0, 0.0, 0.0), (0.0, float("nan"), 0.0), (0.0, math.radians(11), 0.0)):
            with self.assertRaises(ValueError):
                controller.euler(*angles)
        sim.place.assert_not_called()

    def test_interrupted_pitch_can_return_to_neutral_without_budget(self):
        from types import SimpleNamespace

        sim = SimpleNamespace(pose=[0, 0, 0], body_pitch_deg=0.0, motion_speed=0.0, t=0.0)

        def place(pose, *, pitch_deg, update_viewer):
            sim.body_pitch_deg = pitch_deg

        sim.place = place

        class Budget:
            checks = 0

            def check(self):
                self.checks += 1
                if self.checks == 2:
                    raise SweepStopped("LADDER_DEADLINE")

        config = SweepConfig()
        controller = SimulatedPosture(sim, config, Budget())
        with self.assertRaisesRegex(SweepStopped, "LADDER_DEADLINE"):
            controller.euler(0.0, math.radians(-9), 0.0)
        self.assertAlmostEqual(sim.body_pitch_deg, -3.0)
        controller.euler(0.0, 0.0, 0.0, cleanup=True)
        self.assertEqual(sim.body_pitch_deg, 0.0)


class EvidenceSelectionTests(unittest.TestCase):
    def test_exact_search_improves_greedy_and_keeps_label_evidence(self):
        frames = [
            candidate("A", ["1", "2", "3", "4"], 1),
            candidate("B", ["1", "2", "5"], 2),
            candidate("C", ["3", "4", "6"], 2),
            candidate("label", ["label"], 3),
        ]
        result = select_evidence(frames, ["1", "2", "3", "4", "5", "6", "label"], asset_id="LAD-1")
        self.assertEqual({f["image_id"] for f in result["selected"]}, {"B", "C", "label"})
        self.assertEqual(result["optimality"], "proven_for_captured_candidate_pool")
        self.assertFalse(result["missing"])

    def test_duplicates_cannot_remove_unique_fault_conflict_or_complementary_coverage(self):
        frames = [
            candidate("left", ["left", "fault"], digest="same"),
            candidate("right", ["right", "conflict"], digest="same"),
            candidate("bad", ["unseen"]),
        ]
        frames[-1]["quality_accepted"] = False
        result = select_evidence(frames, ["left", "right", "fault", "conflict", "unseen"], asset_id="LAD-1")
        self.assertEqual(result["selected_count"], 2)
        self.assertEqual(result["missing"], ["unseen"])
        with self.assertRaises(ValueError):
            select_evidence([candidate("foreign", ["left"], asset="LAD-2")], ["left"], asset_id="LAD-1")

    def test_bounded_search_discloses_heuristic(self):
        frames = [candidate("A", ["1", "2"]), candidate("B", ["2", "3"])]
        result = select_evidence(frames, ["1", "2", "3"], asset_id="LAD-1", max_nodes=1)
        self.assertEqual(result["optimality"], "bounded_heuristic")
        self.assertFalse(result["missing"])

    def test_archive_uses_selected_original_bytes_and_rejects_escape(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            data = b"original image bytes"
            (root / "original.png").write_bytes(data)
            (root / "unused.png").write_bytes(b"not selected")
            frame = dict(path="original.png", sha256=hashlib.sha256(data).hexdigest())
            report = package_selected(root, {"selected": [frame]})
            self.assertFalse(report["uploaded"])
            with zipfile.ZipFile(root / report["path"]) as archive:
                self.assertEqual(archive.read("original.png"), data)
                self.assertNotIn("unused.png", archive.namelist())
                self.assertTrue(all(i.compress_type == zipfile.ZIP_STORED for i in archive.infolist()))
            (root / "selected-manifest.json").write_text(json.dumps({"selected": [frame]}))
            self.assertEqual(package_bounded(root)["status"], "PACKAGED")
            frame["path"] = "../outside.png"
            with self.assertRaises(ValueError):
                package_selected(root, {"selected": [frame]})
            self.assertFalse((root / "selected-evidence.zip.tmp").exists())
            frame["path"] = "original.png"
            with self.assertRaisesRegex(RuntimeError, "PACKAGE_SIZE_BUDGET"):
                package_selected(root, {"selected": [frame]}, max_bytes=1)

    def test_package_worker_timeout_is_bounded(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "selected-manifest.json").write_text('{"selected":[]}')
            started = time.monotonic()
            with self.assertRaisesRegex(RuntimeError, "PACKAGE_BUDGET"):
                package_bounded(root, budget_s=0.001)
            self.assertLess(time.monotonic() - started, 2)


@unittest.skipUnless(
    importlib.util.find_spec("numpy") and importlib.util.find_spec("PIL"),
    "Simulation image dependencies required",
)
class EvidenceWriterTests(unittest.TestCase):
    def test_writer_preserves_originals_and_never_reuses_ids(self):
        import numpy as np

        with tempfile.TemporaryDirectory() as directory:
            writer = EvidenceWriter(directory)
            try:
                frame = {"image_id": "test-1"}
                image = np.zeros((16, 16, 3), dtype=np.uint8)
                saved = writer.submit(frame, image, np.ones((16, 16))).result(timeout=10)
                path = Path(directory) / saved["path"]
                data = path.read_bytes()
                self.assertEqual(hashlib.sha256(data).hexdigest(), saved["sha256"])
                sidecar = json.loads((Path(directory) / "frames" / "test-1.json").read_text())
                self.assertEqual(sidecar["sha256"], saved["sha256"])
                with self.assertRaises(ValueError):
                    writer.submit(frame, image, np.ones((16, 16)))
                self.assertEqual(path.read_bytes(), data)
            finally:
                writer.close(timeout=1)

    def test_disconnect_cannot_discard_already_buffered_acknowledgements(self):
        import io
        import pickle
        import threading
        from concurrent.futures import Future
        from unittest.mock import Mock

        writer = EvidenceWriter.__new__(EvidenceWriter)
        writer.lock = threading.Lock()
        future = Future()
        writer.pending = {"complete": future}
        writer.identities = {"complete"}
        writer.acknowledged = set()
        writer.saved = []
        writer.slots = threading.BoundedSemaphore(1)
        writer.slots.acquire()
        record = {"image_id": "complete", "sha256": "sealed-original"}
        writer.process = Mock(stdout=io.BytesIO(pickle.dumps(record)))
        writer._fail_pending("SAVE_WORKER_DISCONNECTED")
        writer._receive()
        self.assertEqual(writer.saved, [record])
        self.assertTrue(future.done())

    @unittest.skipUnless(os.name == "posix", "Requires a stopped private child process")
    def test_stalled_writer_is_terminated_without_shutdown_hang(self):
        import signal

        import numpy as np

        with tempfile.TemporaryDirectory() as directory:
            writer = EvidenceWriter(directory)
            os.kill(writer.process.pid, signal.SIGSTOP)
            future = writer.submit(
                {"image_id": "stalled"}, np.zeros((8, 8, 3), dtype=np.uint8), np.ones((8, 8))
            )
            started = time.monotonic()
            writer.close(timeout=0.02)
            self.assertLess(time.monotonic() - started, 2)
            self.assertIsNotNone(writer.process.poll())
            with self.assertRaises(RuntimeError):
                future.result(timeout=1)


@unittest.skipUnless(
    os.environ.get("ULTRON_RENDER_TESTS") == "1"
    and importlib.util.find_spec("mujoco")
    and importlib.util.find_spec("zxingcpp"),
    "Enable rendered tests with sim and barcode extras",
)
class RenderedSweepTests(unittest.TestCase):
    def test_euler_mock_moves_fixed_camera_up_down_and_back_to_neutral(self):
        import numpy as np

        from ultron.mujoco_sim import Simulation
        from ultron.scene import scenarios

        with tempfile.TemporaryDirectory() as directory:
            sim = Simulation([scenarios()[2]], directory, clear_clutter=True)
            try:
                config = SweepConfig(pitch_limit_deg=10.0)
                controller = SimulatedPosture(sim, config, SweepBudget(config))
                mount = sim.model.cam_quat[sim.camera_id].copy()
                neutral = sim.data.cam_xmat[sim.camera_id].copy()
                controller.euler(0.0, math.radians(-8), 0.0)
                up, up_image, _, _ = sim.capture(save=False)
                up_rotation = sim.data.cam_xmat[sim.camera_id].copy()
                controller.euler(0.0, math.radians(8), 0.0)
                down, down_image, _, _ = sim.capture(save=False)
                down_rotation = sim.data.cam_xmat[sim.camera_id].copy()
                self.assertAlmostEqual(up["body_rpy_deg"][1], -8.0)
                self.assertAlmostEqual(down["body_rpy_deg"][1], 8.0)
                self.assertFalse(np.allclose(up_rotation, down_rotation))
                self.assertFalse(np.array_equal(up_image, down_image))
                np.testing.assert_allclose(sim.model.cam_quat[sim.camera_id], mount)
                controller.euler(0.0, 0.0, 0.0)
                np.testing.assert_allclose(sim.data.cam_xmat[sim.camera_id], neutral, atol=1e-12)
            finally:
                sim.close()

    def test_fixed_camera_body_pitch_changes_pose_not_camera_mount(self):
        import numpy as np

        from ultron.mujoco_sim import Simulation
        from ultron.scene import scenarios

        with tempfile.TemporaryDirectory() as directory:
            sim = Simulation([scenarios()[2]], directory, clear_clutter=True)
            try:
                mount = sim.model.cam_quat[sim.camera_id].copy()
                original = sim.data.cam_xmat[sim.camera_id].copy()
                sim.place(sim.pose, pitch_deg=-15)
                np.testing.assert_allclose(sim.model.cam_quat[sim.camera_id], mount)
                self.assertFalse(np.allclose(sim.data.cam_xmat[sim.camera_id], original))
                frame, _, _, _ = sim.capture(save=False)
                self.assertEqual(frame["body_rpy_deg"], [0.0, -15, 0.0])
                sim.place(sim.pose)
                self.assertEqual(sim.body_pitch_deg, 0)
                from unittest.mock import Mock

                cancelled = Mock()
                cancelled.sync.side_effect = RuntimeError("Viewer closed")
                sim.viewer = cancelled
                sim.place(sim.pose, pitch_deg=-15, update_viewer=False)
                sim.place(sim.pose, update_viewer=False)
                self.assertEqual(sim.body_pitch_deg, 0)
                cancelled.sync.assert_not_called()
                sim.viewer = None
            finally:
                sim.close()

    def test_complete_sweep_decodes_pixels_preserves_coverage_and_archives(self):
        from ultron.evidence_sweep import run_sweep

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "sweep"
            report = run_sweep(root, package=True)
            self.assertEqual(report["capture_stop"], "SWEEP_FINISHED")
            self.assertTrue(report["body_neutral"])
            self.assertEqual(report["label"]["status"], "FOUND")
            self.assertEqual(report["label"]["codes"][0]["text"], "SIM-LAD-001")
            self.assertFalse([cell for cell in report["missing"] if cell.startswith("sector:")])
            self.assertLess(report["selected_frames"], report["captured_frames"])
            selection = json.loads((root / "selected-manifest.json").read_text())
            self.assertEqual(
                set().union(*(set(f["covers"]) for f in selection["selected"])) & set(selection["required"]),
                set(selection["covered"]),
            )
            self.assertEqual(report["package"]["status"], "PACKAGED")
            self.assertFalse(report["safe_to_use"])
            self.assertTrue((root / "gallery.html").exists())

    def test_missing_barcode_recovery_is_bounded_and_fault_dominates(self):
        from ultron.evidence_sweep import run_sweep

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "missing"
            missing = run_sweep(root, variant="no-barcode", config=SweepConfig(pitch_limit_deg=5.0))
            self.assertNotEqual(missing["label"]["status"], "FOUND")
            self.assertIn("label:identity", missing["missing"])
            self.assertEqual(missing["recovery_count"], 1)
            self.assertTrue(missing["body_neutral"])
            events = [json.loads(line) for line in (root / "sweep-events.jsonl").read_text().splitlines()]
            poses = [event for event in events if event["state"] in ("PITCH", "NEUTRAL")]
            self.assertTrue(poses)
            self.assertTrue(all(abs(event["pitch_deg"]) <= 5.0 for event in poses))
            self.assertTrue(
                all(event["interface"] == "IN_PROCESS_KINEMATIC_EULER_MOCK_NO_DDS" for event in poses)
            )
            fault = run_sweep(Path(directory) / "fault", variant="fault")
            self.assertEqual(fault["capture_stop"], "SYNTHETIC_HARD_FAIL")
            self.assertEqual(fault["status"], "FLAGGED_SYNTHETIC_FIXTURE")
            self.assertEqual(fault["recovery_count"], 0)
            self.assertTrue(fault["faults"])

    def test_blocked_sector_and_frame_cap_preserve_partial_originals(self):
        from ultron.evidence_sweep import run_sweep

        with tempfile.TemporaryDirectory() as directory:
            blocked = run_sweep(Path(directory) / "blocked", variant="blocked")
            self.assertTrue(blocked["rejected_poses"])
            self.assertTrue(any(c.startswith("sector:2:") for c in blocked["missing"]))
            root = Path(directory) / "limited"
            limited = run_sweep(root, config=SweepConfig(max_frames=3))
            self.assertEqual(limited["capture_stop"], "FRAME_BUDGET")
            self.assertEqual(limited["captured_frames"], 3)
            self.assertTrue(limited["body_neutral"])
            self.assertEqual(len(list((root / "frames").glob("*.png"))), 3)
