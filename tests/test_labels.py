"""Label reader: Prüfplakette status rules, barcode cross-check, crop geometry and one offline run."""
import json
from pathlib import Path
import tempfile
import unittest

try:
    import cv2  # noqa: F401
    import numpy as np
    from PIL import Image, ImageDraw
    import zxingcpp  # noqa: F401
except ImportError:
    raise unittest.SkipTest("labels extra (Pillow, numpy, opencv, zxing-cpp) not installed")

from ultron.labels import fuse, locate, pipeline, score, zoom

TODAY = (2026, 11)


def sticker(**kw):
    base = {"kind": "round_sticker", "marked": True, "month": 3, "year": 2027, "legible": True,
            "damaged": False, "confidence": 0.9, "literal_text": "", "image": 0}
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
        self.assertEqual(self.status(kind="handwritten_grid", marked=False, month=None, year=None)[0], fuse.MISSING)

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
        return {"fields": {k: {"value": v, "confidence": 0.9, "image": 0} for k, v in fields.items()},
                "plakette": sticker(), "endkontrolle_seen": True, "notes": ""}

    def test_barcode_corrects_near_miss_and_confirms_exact(self):
        page = fuse.fuse(self.reading(inventar_nr="LE734Z55", artikel_typ_nr="3257708"),
                         [{"text": "LE734255", "format": "Code128"}, {"text": "3257708", "format": "EAN8"}],
                         [{"photo": "a.jpg", "cls": "type_instruction_label", "box": [0, 0, 10, 10]}], True, TODAY)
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
        page = fuse.fuse(self.reading(hersteller="HACA", anzahl_stufen=8), [], [], True, TODAY)
        master = fuse.to_master_data(page)
        self.assertEqual((master["hersteller"], master["anzahl_sprossen"], master["naechste_pruefung"]),
                         ("HACA", 8, "03/2027"))


class GeometryTest(unittest.TestCase):
    def test_padded_box_is_clipped(self):
        self.assertEqual(zoom.pixel_box([0, 0, 1000, 1000], (300, 200)), (0, 0, 300, 200))
        x0, y0, x1, y1 = zoom.pixel_box([400, 400, 600, 600], (1000, 1000))
        self.assertEqual((x0, y0, x1, y1), (370, 370, 630, 630))

    def test_qwen_pixel_boxes_converted(self):
        self.assertEqual(locate.to_thousandths([100, 200, 1200, 1400], (1500, 2000)), [66.66666666666667, 100.0, 800.0, 700.0])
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
            return {"detections": [
                {"cls": "type_instruction_label", "box": [300, 100, 700, 900], "confidence": 0.9, "note": ""},
                {"cls": "pruefplakette", "box": [400, 700, 600, 850], "confidence": 0.8, "note": ""},
                {"cls": "pruefplakette", "box": [5000, 1, 2, 3], "confidence": 0.8, "note": "bad box"}]}
        return {"fields": {"hersteller": {"value": "HACA", "confidence": 0.95, "image": 0},
                           "artikel_typ_nr": {"value": "8275050006", "confidence": 0.9, "image": 0}},
                "plakette": sticker(month=6, year=2027, image=2), "endkontrolle_seen": False, "notes": ""}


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
            self.assertEqual((page["hersteller"], page["plakette_status"], page["naechste_pruefung_mm_yyyy"]),
                             ("HACA", fuse.VALID, "06/2027"))
            self.assertEqual([name for name, _ in vlm.calls], ["locate", "locate", "read"])
            # two label crops + two sticker crops (one embedded) + one overview, the bad box dropped
            self.assertEqual(vlm.calls[-1][1], 5)
            sharp, blurred = sorted(record["views"], key=lambda v: v["photo"])
            self.assertGreater(sharp["best_score"], blurred["best_score"])
            self.assertTrue(all((Path(tmp) / "out" / c["file"]).is_file() for c in record["crops"]))
            json.dumps(record, default=str)


if __name__ == "__main__":
    unittest.main()
