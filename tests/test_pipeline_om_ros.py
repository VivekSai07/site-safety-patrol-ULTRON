import threading
import time
import unittest
from types import SimpleNamespace

from ultron.pipeline.om_ros import OmRosDetector, to_detection
from ultron.protocol.frames import Frame


def item(label="ladder", box=(320, 180, 640, 540), oracle=False, score=0.8):
    return SimpleNamespace(label=label, confidence=score, is_oracle=oracle, image_width=1280, image_height=720,
                           bbox_x_min=box[0], bbox_y_min=box[1], bbox_x_max=box[2], bbox_y_max=box[3])


def array(stamp, *items):
    sec = int(stamp)
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=round((stamp - sec) * 1e9))),
                           detections=list(items))


def frame(stamp):
    return Frame(image=None, name=f"f{stamp}", stamp=stamp)


class OmRosDetectorTest(unittest.TestCase):
    def test_pixel_box_becomes_thousandths_and_label_a_catalog_kind(self):
        detection = to_detection(item("aluminium stepladder"))
        self.assertEqual(detection.kind, "ladder")
        self.assertEqual(detection.box, [250, 250, 500, 750])
        self.assertAlmostEqual(detection.score, 0.8)
        self.assertIsNone(to_detection(item("person")))
        self.assertIsNone(to_detection(SimpleNamespace(**{**vars(item()), "image_width": 0})))

    def test_frames_match_the_nearest_array_within_tolerance(self):
        detector = OmRosDetector(tolerance=0.05, wait=0)
        detector.accept(array(10.00, item()))
        detector.accept(array(10.20, item(), item(box=(0, 0, 128, 72))))
        self.assertEqual(len(detector.detect(frame(10.01))), 1)
        self.assertEqual(len(detector.detect(frame(10.22))), 2)
        self.assertEqual(detector.detect(frame(10.10)), [])

    def test_oracle_detections_are_dropped_unless_asked_for(self):
        detector = OmRosDetector(wait=0)
        detector.accept(array(1.0, item(oracle=True)))
        self.assertEqual(detector.detect(frame(1.0)), [])
        self.assertEqual(detector.dropped, {"oracle": 1})
        simulation = OmRosDetector(wait=0, oracle=True)
        simulation.accept(array(1.0, item(oracle=True)))
        self.assertEqual(len(simulation.detect(frame(1.0))), 1)

    def test_detect_waits_for_an_answer_that_arrives_late(self):
        detector = OmRosDetector(wait=1.0)
        threading.Timer(0.05, detector.accept, (array(5.0, item()),)).start()
        started = time.monotonic()
        self.assertEqual(len(detector.detect(frame(5.0))), 1)
        self.assertLess(time.monotonic() - started, 0.9)


if __name__ == "__main__":
    unittest.main()
