import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch


class ObjectMapInputTest(unittest.TestCase):
    def test_missing_map_and_nonpositive_budget_fail(self):
        from ultron.labels.__main__ import objectmap_ladders

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with self.assertRaises((ValueError, OSError)):
                objectmap_ladders(root)
            with self.assertRaises(ValueError):
                objectmap_ladders(root, max_photos=0)

    def test_rejects_keyframe_outside_map_and_duplicate_photo_names(self):
        from ultron.labels.__main__ import objectmap_ladders

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "map"
            root.mkdir()
            (root / "objects.json").write_text(json.dumps([{"id": "LAD-001", "kind": "ladder"}]))
            outside = Path(tmp) / "photo.jpg"
            outside.write_bytes(b"x")

            def k(file, ident):
                return {
                    "id": ident,
                    "object_id": "LAD-001",
                    "file": file,
                    "stamp": 0.0,
                    "box": [0, 0, 500, 900],
                }

            (root / "keyframes.json").write_text(json.dumps([k("../photo.jpg", "KF-1")]))
            with self.assertRaises(ValueError):
                objectmap_ladders(root)
            for folder in ("a", "b"):
                (root / folder).mkdir()
                (root / folder / "same.jpg").write_bytes(b"x")
            (root / "keyframes.json").write_text(
                json.dumps([k("a/same.jpg", "KF-1"), k("b/same.jpg", "KF-2")])
            )
            with self.assertRaises(ValueError):
                objectmap_ladders(root)

    def test_empty_plan_does_not_initialize_backend(self):
        from ultron.labels.__main__ import main

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "objects.json").write_text("[]")
            (root / "keyframes.json").write_text("[]")
            with patch("ultron.labels.__main__.pipeline.backend") as backend:
                self.assertNotEqual(main(["--objectmap", str(root)]), 0)
                backend.assert_not_called()

    def test_map_input_passes_selected_evidence_without_dataset_expectations(self):
        from ultron.labels.__main__ import main

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "objects.json").write_text(json.dumps([{"id": "LAD-001", "kind": "ladder"}]))
            (root / "keyframes.json").write_text(
                json.dumps(
                    [
                        {
                            "id": "KF-1",
                            "object_id": "LAD-001",
                            "file": "photo.jpg",
                            "stamp": 3.0,
                            "box": [0, 0, 500, 900],
                            "sharpness": 100,
                        }
                    ]
                )
            )
            (root / "photo.jpg").write_bytes(b"x")
            output = root / "out"
            (output / "ollama").mkdir(parents=True)
            record = {"page1": {"plakette_status": "ILLEGIBLE"}, "seconds": 0, "errors": []}
            config = {"model": "fixture", "vlm": None, "max_side": 10, "box_pixels": False, "max_images": 1}
            with (
                patch("ultron.labels.__main__.pipeline.backend", return_value=config),
                patch("ultron.labels.__main__.pipeline.run_ladder", return_value=record) as run,
                patch("ultron.labels.__main__.report.build", return_value=output / "report.html") as report,
            ):
                self.assertEqual(
                    main(
                        [
                            "--objectmap",
                            str(root),
                            "--backend",
                            "ollama",
                            "--dataset",
                            str(root / "missing.json"),
                            "--out",
                            str(output),
                        ]
                    ),
                    0,
                )
            self.assertEqual(run.call_args.args[1], [root / "photo.jpg"])
            self.assertEqual(report.call_args.args[1], {})

    def test_map_default_never_selects_cloud(self):
        from ultron.labels.__main__ import main

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "objects.json").write_text(json.dumps([{"id": "LAD-001", "kind": "ladder"}]))
            (root / "keyframes.json").write_text(
                json.dumps(
                    [
                        {
                            "id": "KF-1",
                            "object_id": "LAD-001",
                            "file": "photo.jpg",
                            "stamp": 0,
                            "box": [0, 0, 500, 900],
                        }
                    ]
                )
            )
            (root / "photo.jpg").write_bytes(b"x")
            output = root / "out"
            (output / "ollama").mkdir(parents=True)
            (output / "cloud").mkdir()
            config = {"model": "fixture", "vlm": None, "max_side": 10, "box_pixels": False, "max_images": 1}
            record = {"page1": {"plakette_status": "ILLEGIBLE"}, "seconds": 0, "errors": []}
            with (
                patch("ultron.labels.__main__.pipeline.backend", return_value=config) as backend,
                patch("ultron.labels.__main__.pipeline.run_ladder", return_value=record),
                patch("ultron.labels.__main__.report.build", return_value=output / "report.html"),
            ):
                self.assertEqual(main(["--objectmap", str(root), "--out", str(output)]), 0)
            self.assertEqual([call.args[0] for call in backend.call_args_list], ["ollama"])

    def test_few_keyframes_per_ladder_best_of_each_side_first(self):
        from ultron.labels.__main__ import objectmap_ladders

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "keyframes").mkdir()
            objects = [
                {"id": "LAD-001", "kind": "ladder"},
                {"id": "LAD-002", "kind": "ladder", "status": "MOVED"},
                {"id": "FEX-001", "kind": "fire_extinguisher"},
            ]
            frames = []
            for name, obj, side, sharp in (
                ("a", "LAD-001", 0, 900),
                ("b", "LAD-001", 0, 800),
                ("c", "LAD-001", 1, 50),
                ("d", "LAD-001", 2, 400),
                ("e", "LAD-002", 0, 900),
                ("f", "FEX-001", 0, 900),
            ):
                (root / "keyframes" / f"{name}.jpg").write_bytes(b"x")
                frames.append(
                    {
                        "id": f"KF-{len(frames) + 1}",
                        "object_id": obj,
                        "file": f"keyframes/{name}.jpg",
                        "stamp": 0.0,
                        "box": [0, 0, 500, 900],
                        "side": side,
                        "sharpness": sharp,
                    }
                )
            (root / "objects.json").write_text(json.dumps(objects))
            (root / "keyframes.json").write_text(json.dumps(frames))
            plan = objectmap_ladders(root, max_photos=3)
            self.assertEqual(list(plan), ["LAD-001"])
            self.assertEqual([p.name for p in plan["LAD-001"]], ["a.jpg", "d.jpg", "c.jpg"])
            self.assertEqual([p.name for p in objectmap_ladders(root, max_photos=4)["LAD-001"]][-1], "b.jpg")
            self.assertEqual(objectmap_ladders(root, only=["LAD-009"]), {})


if __name__ == "__main__":
    unittest.main()
