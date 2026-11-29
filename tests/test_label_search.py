import tempfile
import unittest
from pathlib import Path

from ultron import label_search

try:
    import numpy as np
    import zxingcpp
    from PIL import Image
except ImportError:  # optional decoder
    zxingcpp = None


def _run_with(frames):
    root = Path(tempfile.mkdtemp())
    (root / "frames").mkdir()
    for name, image in frames.items():
        image.save(root / "frames" / name)
    return root


@unittest.skipIf(zxingcpp is None, "zxing-cpp not installed")
class LabelSearchTest(unittest.TestCase):
    def barcode(self, scale=3):
        code = zxingcpp.write_barcode_to_image(
            zxingcpp.create_barcode("LAD-001", zxingcpp.BarcodeFormat.Code128)
        )
        small = Image.fromarray(np.asarray(code)).convert("RGB")
        canvas = Image.new("RGB", (640, 480), (200, 200, 200))
        canvas.paste(small.resize((small.width * scale, 40)), (20, 200))
        return canvas

    def test_found_in_saved_frame_stops_escalation(self):
        run = _run_with({"0001.jpg": self.barcode(3)})
        report = label_search.search_run(run)
        self.assertEqual(report["status"], "FOUND")
        self.assertEqual(report["codes"][0]["text"], "LAD-001")
        self.assertEqual([s["stage"] for s in report["stages_tried"]], ["RAW_FRAMES"])

    def test_missing_label_escalates_then_manual_review(self):
        run = _run_with({"0001.jpg": Image.new("RGB", (640, 480), (90, 90, 90))})
        calls = []

        def more(stage):
            calls.append(stage)
            return [(stage, Image.new("RGB", (320, 240), (60, 60, 60)))]

        report = label_search.search_run(run, request_more=more)
        self.assertEqual(report["status"], "LABEL_UNREADABLE")
        self.assertEqual(report["next"], "MANUAL_REVIEW")
        self.assertEqual(calls, ["CLOSEUP_BURST"])

    def test_extra_pose_recovers_label(self):
        run = _run_with({"0001.jpg": Image.new("RGB", (640, 480), (90, 90, 90))})
        report = label_search.search_run(run, request_more=lambda s: [("close", self.barcode(3))])
        self.assertEqual(report["status"], "FOUND")
        self.assertEqual(report["stages_tried"][-1]["stage"], "CLOSEUP_BURST")


class DecoderMissingTest(unittest.TestCase):
    def test_zero_recovery_budget_never_requests_motion(self):
        from unittest.mock import patch

        from PIL import Image as PILImage

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "frames").mkdir()
            PILImage.new("RGB", (8, 8)).save(root / "frames" / "frame.jpg")
            with patch.object(label_search, "decode_image", return_value=[]):
                callback = unittest.mock.Mock()
                label_search.search_run(root, request_more=callback, retry_budget=0)
                callback.assert_not_called()

    def test_reports_unavailable_not_absent(self):
        original = label_search._decoder
        label_search._decoder = lambda: None
        try:
            from PIL import Image as PILImage

            run = _run_with({"0001.jpg": PILImage.new("RGB", (64, 64))})
            self.assertEqual(label_search.search_run(run)["status"], "DECODER_UNAVAILABLE")
        finally:
            label_search._decoder = original

    def test_full_initial_pool_does_not_starve_late_recovery(self):
        from unittest.mock import patch

        from PIL import Image as PILImage

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "frames").mkdir()
            for i in range(label_search.MAX_FRAMES):
                PILImage.new("RGB", (8, 8)).save(root / "frames" / f"{i:04}.jpg")
            extra = PILImage.new("RGB", (16, 16))

            def decode(image, enhance=False):
                return [{"text": "late", "format": "fixture", "variant": "raw"}] if image.width == 16 else []

            with patch.object(label_search, "decode_image", decode):
                result = label_search.search_run(root, request_more=lambda stage: [("late", extra)])
            self.assertEqual(result["status"], "FOUND")
            self.assertEqual(result["codes"][0]["frame"], "late")


if __name__ == "__main__":
    unittest.main()
