import json
from pathlib import Path
import tempfile
import unittest


class ObjectMapInputTest(unittest.TestCase):
    def test_few_keyframes_per_ladder_best_of_each_side_first(self):
        from ultron.labels.__main__ import objectmap_ladders
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "keyframes").mkdir()
            objects = [{"id": "LAD-001", "kind": "ladder"}, {"id": "LAD-002", "kind": "ladder", "status": "MOVED"},
                       {"id": "FEX-001", "kind": "fire_extinguisher"}]
            frames = []
            for name, obj, side, sharp in (("a", "LAD-001", 0, 900), ("b", "LAD-001", 0, 800), ("c", "LAD-001", 1, 50),
                                           ("d", "LAD-001", 2, 400), ("e", "LAD-002", 0, 900), ("f", "FEX-001", 0, 900)):
                (root / "keyframes" / f"{name}.jpg").write_bytes(b"x")
                frames.append({"id": f"KF-{len(frames) + 1}", "object_id": obj, "file": f"keyframes/{name}.jpg",
                               "stamp": 0.0, "box": [0, 0, 500, 900], "side": side, "sharpness": sharp})
            (root / "objects.json").write_text(json.dumps(objects))
            (root / "keyframes.json").write_text(json.dumps(frames))
            plan = objectmap_ladders(root, max_photos=3)
            self.assertEqual(list(plan), ["LAD-001"])
            self.assertEqual([p.name for p in plan["LAD-001"]], ["a.jpg", "d.jpg", "c.jpg"])
            self.assertEqual([p.name for p in objectmap_ladders(root, max_photos=4)["LAD-001"]][-1], "b.jpg")
            self.assertEqual(objectmap_ladders(root, only=["LAD-009"]), {})


if __name__ == "__main__":
    unittest.main()
