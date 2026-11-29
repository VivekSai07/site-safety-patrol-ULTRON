"""Label reader: Prüfplakette status rules, barcode cross-check, crop geometry and one offline run."""

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

try:
    import cv2  # noqa: F401
    import numpy as np
    import zxingcpp  # noqa: F401
    from PIL import Image, ImageDraw
except ImportError:
    raise unittest.SkipTest("labels extra (Pillow, numpy, opencv, zxing-cpp) not installed")

from ultron.labels import fuse, locate, pipeline, score, zoom
from ultron.labels.read import READ_SCHEMA
from ultron.protocol.frames import Frame
from ultron.protocol.vlm import OpenAIVlm

TODAY = (2026, 11)


def sticker(**kw):
    base = {
        "kind": "round_sticker",
        "marked": True,
        "month": 3,
        "year": 2027,
        "legible": True,
        "damaged": False,
        "confidence": 0.9,
        "literal_text": "",
        "image": 0,
        "box": [100, 100, 600, 600],
    }
    base.update(kw)
    return base


class StatusTest(unittest.TestCase):
    def status(self, label_seen=True, **kw):
        return fuse.plakette_status(sticker(**kw), label_seen, TODAY)

    def test_valid_through_current_month(self):
        self.assertEqual(self.status(month=11, year=2026)[:2], (fuse.VALID, "11/2026"))

    def test_expired_last_month(self):
        self.assertEqual(self.status(month=10, year=2026)[0], fuse.EXPIRED)

    def test_two_digit_year(self):
        self.assertEqual(self.status(month=4, year=26)[:2], (fuse.EXPIRED, "04/2026"))

    def test_damaged_is_illegible(self):
        status, due, flags = self.status(damaged=True)
        self.assertEqual((status, due), (fuse.ILLEGIBLE, None))
        self.assertIn(fuse.FLAG_DAMAGED, flags)

    def test_unpunched_round_sticker_is_illegible_not_valid(self):
        status, _, flags = self.status(marked=False, month=None, year=None)
        self.assertEqual(status, fuse.ILLEGIBLE)
        self.assertIn(fuse.FLAG_UNMARKED, flags)

    def test_empty_grid_is_missing(self):
        self.assertEqual(
            self.status(kind="handwritten_grid", marked=False, month=None, year=None)[0], fuse.MISSING
        )

    def test_none_seen_with_label_is_missing_without_label_illegible(self):
        self.assertEqual(self.status(kind="none_seen")[0], fuse.MISSING)
        status, _, flags = self.status(label_seen=False, kind="none_seen")
        self.assertEqual(status, fuse.ILLEGIBLE)
        self.assertIn(fuse.FLAG_NO_LABEL, flags)

    def test_low_confidence_or_bad_month(self):
        self.assertEqual(self.status(confidence=0.2)[0], fuse.ILLEGIBLE)
        self.assertEqual(self.status(month=13)[0], fuse.ILLEGIBLE)


class FuseTest(unittest.TestCase):
    def reading(self, **fields):
        return {
            "fields": {
                k: {"value": v, "confidence": 0.9, "image": 0, "box": [100, 100, 900, 300]}
                for k, v in fields.items()
            },
            "plakette": sticker(),
            "endkontrolle_seen": True,
            "notes": "",
        }

    def test_barcode_corrects_near_miss_and_confirms_exact(self):
        page = fuse.fuse(
            self.reading(inventar_nr="LE734Z55", artikel_typ_nr="3257708"),
            [{"text": "LE734255", "format": "Code128"}, {"text": "3257708", "format": "EAN8"}],
            [{"photo": "a.jpg", "cls": "type_instruction_label", "box": [0, 0, 10, 10]}],
            True,
            TODAY,
        )
        self.assertEqual(page["inventar_nr"], "LE734255")
        self.assertEqual(page["evidence"]["inventar_nr"]["method"], "barcode")
        self.assertEqual(page["evidence"]["artikel_typ_nr"]["method"], "barcode+vlm")
        self.assertIn(fuse.FLAG_ENDKONTROLLE, page["flags"])
        self.assertTrue(page["needs_manual_review"])
        self.assertNotIn("safe_to_use", page)

    def test_low_confidence_field_dropped(self):
        reading = self.reading(hersteller="HACA")
        reading["fields"]["hersteller"]["confidence"] = 0.1
        page = fuse.fuse(reading, [], [], True, TODAY)
        self.assertIsNone(page["hersteller"])
        self.assertEqual(page["evidence"]["hersteller"]["dropped"], "HACA")

    def test_master_data_keys(self):
        page = fuse.fuse(
            self.reading(hersteller="HACA", anzahl_stufen=8), [], [{"photo": "a.jpg"}], True, TODAY
        )
        master = fuse.to_master_data(page)
        self.assertEqual(
            (master["hersteller"], master["anzahl_sprossen"], master["naechste_pruefung"]),
            ("HACA", 8, "03/2027"),
        )

    def test_valid_date_still_requires_human_review(self):
        page = fuse.fuse(
            {"fields": {}, "plakette": sticker(), "endkontrolle_seen": False},
            [],
            [{"photo": "a.jpg"}],
            True,
            TODAY,
        )
        self.assertEqual(page["plakette_status"], fuse.VALID)
        self.assertTrue(page["needs_manual_review"])


class GeometryTest(unittest.TestCase):
    def test_padded_box_is_clipped(self):
        self.assertEqual(zoom.pixel_box([0, 0, 1000, 1000], (300, 200)), (0, 0, 300, 200))
        x0, y0, x1, y1 = zoom.pixel_box([400, 400, 600, 600], (1000, 1000))
        self.assertEqual((x0, y0, x1, y1), (370, 370, 630, 630))

    def test_qwen_pixel_boxes_converted(self):
        self.assertEqual(
            locate.to_thousandths([100, 200, 1200, 1400], (1500, 2000)),
            [66.66666666666667, 100.0, 800.0, 700.0],
        )
        self.assertEqual(locate.to_thousandths([100, 200, 300, 400], (1500, 2000)), [100, 200, 300, 400])

    def test_score_normalisation(self):
        self.assertTrue(score.match("inventar_nr", "Nr.1", "Nr. 1"))
        self.assertTrue(score.match("leiterlaenge_m", "2.65 m", "2,65"))
        self.assertTrue(score.match("naechste_pruefung_mm_yyyy", "04/2026", ["03/2026", "04/2026"]))
        self.assertFalse(score.match("hersteller", None, "HACA"))


class FakeVlm:
    """Answers locate and read like a model would; records what it was sent."""

    def __init__(self):
        self.calls = []

    def ask(self, prompt, frames, name, schema, quick=True):
        self.calls.append((name, len(frames)))
        if name == "locate":
            return {
                "detections": [
                    {
                        "cls": "type_instruction_label",
                        "box": [300, 100, 700, 900],
                        "confidence": 0.9,
                        "note": "",
                    },
                    {"cls": "pruefplakette", "box": [400, 700, 600, 850], "confidence": 0.8, "note": ""},
                    {"cls": "pruefplakette", "box": [5000, 1, 2, 3], "confidence": 0.8, "note": "bad box"},
                ]
            }
        return {
            "fields": {
                "hersteller": {"value": "HACA", "confidence": 0.95, "image": 0},
                "artikel_typ_nr": {
                    "value": "8275050006",
                    "confidence": 0.9,
                    "image": 0,
                    "box": [100, 400, 900, 500],
                },
            },
            "plakette": sticker(month=6, year=2027, image=2),
            "endkontrolle_seen": False,
            "notes": "",
        }


class OfflineRunTest(unittest.TestCase):
    def test_run_ladder_writes_crops_and_page1(self):
        with tempfile.TemporaryDirectory() as tmp:
            photos = []
            for index, blur in enumerate((0, 6)):
                image = Image.new("RGB", (600, 800), (180, 180, 185))
                draw = ImageDraw.Draw(image)
                for y in range(120, 700, 24):
                    draw.text((200, y), "HACA 8275050006 EN 131", fill=(10, 10, 10))
                if blur:
                    image = Image.fromarray(cv2.GaussianBlur(np.asarray(image), (0, 0), blur))
                path = Path(tmp) / f"view{index}.jpg"
                image.save(path)
                photos.append(path)
            vlm = FakeVlm()
            record = pipeline.run_ladder("haca", photos, vlm, 896, Path(tmp) / "out", TODAY)
            page = record["page1"]
            self.assertEqual(
                (page["hersteller"], page["plakette_status"], page["naechste_pruefung_mm_yyyy"]),
                ("HACA", fuse.VALID, "06/2027"),
            )
            self.assertEqual([name for name, _ in vlm.calls], ["locate", "locate", "read"])
            # two label crops + two sticker crops (one embedded) + one overview, the bad box dropped
            self.assertEqual(vlm.calls[-1][1], 5)
            sharp, blurred = sorted(record["views"], key=lambda v: v["photo"])
            self.assertGreater(sharp["best_score"], blurred["best_score"])
            self.assertTrue(all((Path(tmp) / "out" / c["file"]).is_file() for c in record["crops"]))
            json.dumps(record, default=str)

    def test_image_budget_covers_each_kind_and_keeps_source_indices(self):
        class AllKindsVlm(FakeVlm):
            def ask(self, prompt, frames, name, schema, quick=True):
                if name == "locate":
                    return {
                        "detections": [
                            {"cls": cls, "box": box, "confidence": 0.9, "note": ""}
                            for cls, box in (
                                ("type_instruction_label", [100, 100, 450, 900]),
                                ("pruefplakette", [500, 300, 800, 700]),
                                ("handwritten_id", [600, 100, 900, 250]),
                            )
                        ]
                    }
                self.calls.append((name, len(frames)))
                return {
                    "fields": {
                        "inventar_nr": {
                            "value": "Nr. 1",
                            "confidence": 0.9,
                            "image": 2,
                            "box": [100, 100, 900, 900],
                        }
                    },
                    "plakette": sticker(image=1),
                }

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "view.jpg"
            Image.new("RGB", (600, 800), "white").save(path)
            for budget in (3, 4):
                vlm = AllKindsVlm()
                record = pipeline.run_ladder(
                    "test", [path], vlm, 640, Path(tmp) / str(budget), TODAY, max_images=budget
                )
                self.assertEqual(vlm.calls[-1], ("read", budget))
                self.assertEqual(record["read_sources"][0]["cls"], "type_instruction_label")
                self.assertTrue(record["read_sources"][1]["cls"].startswith("pruefplakette"))
                self.assertEqual(record["read_sources"][2]["cls"], "handwritten_id")
                self.assertEqual(record["page1"]["evidence"]["inventar_nr"]["cls"], "handwritten_id")
                if budget == 4:
                    self.assertEqual(record["read_sources"][3]["cls"], "overview")

    def test_no_detections_sends_overview(self):
        class NoDetectionsVlm(FakeVlm):
            def ask(self, prompt, frames, name, schema, quick=True):
                if name == "locate":
                    return {"detections": []}
                return super().ask(prompt, frames, name, schema, quick)

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "view.jpg"
            Image.new("RGB", (600, 800), "white").save(path)
            vlm = NoDetectionsVlm()
            record = pipeline.run_ladder("test", [path], vlm, 640, Path(tmp) / "out", TODAY, max_images=3)
            self.assertEqual(vlm.calls[-1], ("read", 1))
            self.assertEqual(record["read_sources"][0]["cls"], "overview")


class CompactPromptTest(unittest.TestCase):
    def test_ollama_uses_compact_examples_and_separate_cache(self):
        with tempfile.TemporaryDirectory() as tmp:
            vlm = pipeline.PromptJsonVlm(model="model", triage_model="model", cache_dir=tmp)
            frame = Frame(Image.new("RGB", (20, 20)))
            old_key = hashlib.sha256(b"model\0read it" + frame.jpeg()).hexdigest()[:32]
            (Path(tmp) / f"read-{old_key}.json").write_text('{"old": true}')
            response = {"choices": [{"message": {"content": '{"fields":{}}'}}]}
            with patch.object(OpenAIVlm, "_post", return_value=response) as post:
                self.assertEqual(
                    vlm.ask("read it", [frame], "read", READ_SCHEMA, quick=False), {"fields": {}}
                )
                body = post.call_args.args[0]
                self.assertNotIn("response_format", body)
                prompt = body["messages"][0]["content"][-1]["text"]
                self.assertIn('"fields"', prompt)
                self.assertIn('"plakette"', prompt)
                self.assertNotIn('"properties"', prompt)
                self.assertNotIn('"json_schema"', prompt)
                vlm.ask("read it", [frame], "read", READ_SCHEMA, quick=False)
                self.assertEqual(post.call_count, 1)
            self.assertTrue(list(Path(tmp).glob("read-*.json")))

    def test_backend_budgets(self):
        ollama = pipeline.backend("ollama", None)
        self.assertEqual((ollama["max_side"], ollama["max_images"]), (640, 3))
        with patch.dict("os.environ", {"OPENAI_API_KEY": "test-key"}):
            cloud = pipeline.backend("cloud", None)
        self.assertEqual(cloud["max_images"], 6)


if __name__ == "__main__":
    unittest.main()
