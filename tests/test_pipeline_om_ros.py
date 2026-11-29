import os
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from ultron.pipeline.om_ros import OmRosDetector, to_detection
from ultron.protocol.frames import Frame


def item(label="ladder", box=(320, 180, 640, 540), oracle=False, score=0.8):
    return SimpleNamespace(
        label=label,
        confidence=score,
        is_oracle=oracle,
        backend="oracle_sim" if oracle else "yolo",
        image_width=1280,
        image_height=720,
        bbox_x_min=box[0],
        bbox_y_min=box[1],
        bbox_x_max=box[2],
        bbox_y_max=box[3],
    )


def array(stamp, *items):
    sec = int(stamp)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=round((stamp - sec) * 1e9))),
        detections=list(items),
    )


def frame(stamp):
    return Frame(image=None, name=f"f{stamp}", stamp=stamp)


def ready_detector(*, oracle_backend=False, **kwargs):
    detector = OmRosDetector(**kwargs)
    status = (
        "AVAILABLE backend=oracle_sim ORACLE (simulation ground truth, not learned perception)"
        if oracle_backend
        else "AVAILABLE backend=yolo"
    )
    detector.accept_status(SimpleNamespace(data=status))
    return detector


class OmRosDetectorTest(unittest.TestCase):
    def test_empty_arrays_require_current_trusted_backend_status(self):
        detector = OmRosDetector(wait=0)
        detector.accept(array(1.0))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))
        detector.accept_status(
            SimpleNamespace(
                data="AVAILABLE backend=oracle_sim ORACLE (simulation ground truth, not learned perception)"
            )
        )
        detector.accept(array(2.0))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(2.0))
        detector.accept_status(SimpleNamespace(data="UNAVAILABLE backend=yolo: missing weights"))
        detector.accept(array(3.0))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(3.0))
        detector.accept_status(SimpleNamespace(data="AVAILABLE backend=yolo"))
        detector.accept(array(4.0))
        self.assertEqual(detector.detect(frame(4.0)), [])
        detector.accept_status(SimpleNamespace(data="garbled status"))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(4.0))

    def test_sim_oracle_empty_requires_explicit_opt_in_and_matching_status(self):
        detector = OmRosDetector(wait=0, oracle=True)
        detector.accept_status(
            SimpleNamespace(
                data="AVAILABLE backend=oracle_sim ORACLE (simulation ground truth, not learned perception)"
            )
        )
        detector.accept(array(1.0))
        self.assertEqual(detector.detect(frame(1.0)), [])
        detector.accept_status(SimpleNamespace(data="AVAILABLE backend=yolo"))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))

    def test_detection_must_agree_with_backend_status(self):
        detector = OmRosDetector(wait=0, oracle=True)
        detector.accept_status(SimpleNamespace(data="AVAILABLE backend=yolo"))
        oracle_item = item(oracle=True)
        oracle_item.backend = "oracle_sim"
        detector.accept(array(1.0, oracle_item))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))

    def test_publisher_changes_invalidate_or_reject_cached_arrays(self):
        detector = OmRosDetector(wait=0)
        detector.provenance_check = lambda status, source: (status, source) == (b"status", b"array")
        status = SimpleNamespace(data="AVAILABLE backend=yolo")
        detector.accept_status(status, b"status")
        detector.accept(array(1.0), b"other")
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))
        detector.accept(array(2.0), b"array")
        self.assertEqual(detector.detect(frame(2.0)), [])
        detector.accept_status(status, b"replacement")
        with self.assertRaises(RuntimeError):
            detector.detect(frame(2.0))

    def test_missing_or_unusable_array_is_not_an_empty_detection(self):
        detector = ready_detector(wait=0)
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))
        detector.accept(array(1.0, item(score=float("nan"))))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))
        detector.accept(array(2.0))
        self.assertEqual(detector.detect(frame(2.0)), [])

    def test_invalid_boxes_and_scores_are_dropped(self):
        for box, score in (
            ((0, 0, float("inf"), 500), 0.8),
            ((0, 0, 500, 500), float("nan")),
            ((0, 0, 500, 500), 1.1),
            ((0, 0, 500, 500), -0.1),
        ):
            with self.subTest(box=box, score=score):
                self.assertIsNone(to_detection(item(box=box, score=score)))

    def test_default_requires_same_image_stamp_and_dimensions(self):
        detector = ready_detector(wait=0)
        detector.accept(array(10.0, item()))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(10.01))
        wrong_size = Frame(image=SimpleNamespace(size=(640, 480)), stamp=10.0)
        with self.assertRaises(RuntimeError):
            detector.detect(wrong_size)
        self.assertEqual(len(detector.detect(Frame(image=SimpleNamespace(size=(1280, 720)), stamp=10.0))), 1)

    def test_exact_match_waits_past_neighbor_and_buffer_is_bounded(self):
        detector = ready_detector(wait=0.5, keep=2)
        detector.accept(array(9.9, item()))
        threading.Timer(0.03, detector.accept, (array(10.0, item()),)).start()
        self.assertEqual(len(detector.detect(frame(10.0))), 1)
        detector.accept(array(10.1, item()))
        self.assertEqual(detector.stamps, [10.0, 10.1])

    def test_mismatched_item_stamp_is_ignored(self):
        detector = ready_detector(wait=0)
        detection = item()
        detection.header = array(2.0).header
        detector.accept(array(1.0, detection))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))

    def test_oracle_markers_and_trestle_label(self):
        disguised = item(label="ORACLE_SIM:TRESTLE")
        disguised.backend = "oracle_sim"
        detector = ready_detector(wait=0, oracle_backend=True)
        detector.accept(array(1.0, disguised))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))
        detector = ready_detector(wait=0, oracle=True, oracle_backend=True)
        detector.accept(array(1.0, disguised))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))
        disguised.is_oracle = True
        detector.accept(array(2.0, disguised))
        self.assertEqual(detector.detect(frame(2.0))[0].kind, "ladder")

    def test_bad_configuration_and_live_oracle_are_rejected(self):
        from ultron.pipeline.om_ros import build

        for settings in ({"keep": 0}, {"wait": -1}, {"tolerance": float("nan")}, {"min_score": 2}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                OmRosDetector(**settings)
        with patch("ultron.pipeline.om_ros.subscribe"):
            for option in (
                "/ultron/live/perception/ladder_detections,oracle=1",
                "/ultron/sim/perception/ladder_detections,typo=1",
            ):
                with self.subTest(option=option), self.assertRaises(ValueError):
                    build(option)

    def test_pixel_box_becomes_thousandths_and_label_a_catalog_kind(self):
        detection = to_detection(item("aluminium stepladder"))
        self.assertEqual(detection.kind, "ladder")
        self.assertEqual(detection.box, [250, 250, 500, 750])
        self.assertAlmostEqual(detection.score, 0.8)
        self.assertIsNone(to_detection(item("person")))
        self.assertIsNone(to_detection(SimpleNamespace(**{**vars(item()), "image_width": 0})))

    def test_adapter_can_convert_catalog_labels_but_requires_publisher_to_supply_them(self):
        self.assertEqual(to_detection(item("fire_extinguisher")).kind, "fire_extinguisher")

    def test_frames_match_the_nearest_array_within_tolerance(self):
        detector = ready_detector(tolerance=0.05, wait=0)
        detector.accept(array(10.00, item()))
        detector.accept(array(10.20, item(), item(box=(0, 0, 128, 72))))
        self.assertEqual(len(detector.detect(frame(10.01))), 1)
        self.assertEqual(len(detector.detect(frame(10.22))), 2)
        with self.assertRaises(RuntimeError):
            detector.detect(frame(10.10))

    def test_oracle_detections_are_dropped_unless_asked_for(self):
        detector = ready_detector(wait=0, oracle_backend=True)
        detector.accept(array(1.0, item(oracle=True)))
        with self.assertRaises(RuntimeError):
            detector.detect(frame(1.0))
        self.assertEqual(detector.dropped, {"oracle": 1})
        simulation = ready_detector(wait=0, oracle=True, oracle_backend=True)
        simulation.accept(array(1.0, item(oracle=True)))
        self.assertEqual(len(simulation.detect(frame(1.0))), 1)

    def test_detect_waits_for_an_answer_that_arrives_late(self):
        detector = ready_detector(wait=1.0)
        threading.Timer(0.05, detector.accept, (array(5.0, item()),)).start()
        started = time.monotonic()
        self.assertEqual(len(detector.detect(frame(5.0))), 1)
        self.assertLess(time.monotonic() - started, 0.9)


@unittest.skipUnless(os.environ.get("ULTRON_OM_ROS_GRAPH_TEST") == "1", "isolated ROS graph test not enabled")
class OmRosGraphTest(unittest.TestCase):
    def test_detector_and_ros_source_share_and_close_context(self):
        self.assertEqual(os.environ.get("ROS_DOMAIN_ID"), "71")
        self.assertEqual(os.environ.get("ROS_LOCALHOST_ONLY"), "1")
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from std_msgs.msg import String
        from ultron_b2_interfaces.msg import LadderDetectionArray

        from ultron.pipeline.om_ros import subscribe
        from ultron.protocol.sources import ros2

        rclpy.init()
        publisher = rclpy.create_node("om_ros_source_test_publisher")
        images = publisher.create_publisher(Image, "/ultron/sim/source_image", qos_profile_sensor_data)
        arrays = publisher.create_publisher(
            LadderDetectionArray, "/ultron/sim/perception/ladder_detections", 10
        )
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        status = publisher.create_publisher(String, "/ultron/sim/perception/ladder_detector/status", qos)
        status.publish(String(data="AVAILABLE backend=yolo"))
        detector = OmRosDetector(wait=0.5)
        node = subscribe(detector, "/ultron/sim/perception/ladder_detections")
        mailbox = ros2("/ultron/sim/source_image")
        image, detections = Image(), LadderDetectionArray()
        image.header.stamp.sec = 17
        image.height, image.width, image.encoding, image.step = 2, 2, "rgb8", 6
        image.data = [42] * 12
        detections.header = image.header
        try:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                images.publish(image)
                arrays.publish(detections)
                if mailbox._item is not None and 17 in detector.stamps and detector.backend:
                    break
                time.sleep(0.05)
            self.assertIsNotNone(mailbox._item)
            self.assertEqual(detector.detect(next(iter(mailbox))), [])
        finally:
            publisher.destroy_node()
            rclpy.shutdown()
            mailbox.close()
            node._om_ros_close()
            self.assertFalse(mailbox._thread.is_alive())
            self.assertFalse(node._om_ros_thread.is_alive())

    def test_latched_status_and_empty_array_round_trip(self):
        self.assertEqual(os.environ.get("ROS_DOMAIN_ID"), "71")
        self.assertEqual(os.environ.get("ROS_LOCALHOST_ONLY"), "1")
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from ultron_b2_interfaces.msg import LadderDetection, LadderDetectionArray

        from ultron.pipeline.om_ros import subscribe

        rclpy.init()
        publisher = rclpy.create_node("om_ros_test_publisher")
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        status = publisher.create_publisher(String, "/ultron/sim/perception/ladder_detector/status", qos)
        arrays = publisher.create_publisher(
            LadderDetectionArray, "/ultron/sim/perception/ladder_detections", 10
        )
        status.publish(
            String(
                data="AVAILABLE backend=oracle_sim ORACLE (simulation ground truth, not learned perception)"
            )
        )
        strict, simulation = OmRosDetector(wait=0.2), OmRosDetector(wait=0.2, oracle=True)
        nodes = [subscribe(d, "/ultron/sim/perception/ladder_detections") for d in (strict, simulation)]

        def wait_until(predicate):
            deadline = time.monotonic() + 5
            while not predicate() and time.monotonic() < deadline:
                rclpy.spin_once(publisher, timeout_sec=0.05)
            self.assertTrue(predicate(), "ROS graph did not deliver the expected message")

        def send(stamp, backend=None):
            msg = LadderDetectionArray()
            msg.header.stamp.sec = stamp
            if backend:
                detection = LadderDetection()
                detection.header = msg.header
                detection.backend = backend
                detection.is_oracle = backend == "oracle_sim"
                detection.label = "ORACLE_SIM:TRESTLE" if detection.is_oracle else "ladder"
                detection.confidence = 0.8
                detection.image_width, detection.image_height = 1280, 720
                detection.bbox_x_min, detection.bbox_y_min = 320.0, 180.0
                detection.bbox_x_max, detection.bbox_y_max = 640.0, 540.0
                msg.detections.append(detection)
            arrays.publish(msg)
            wait_until(lambda: stamp in strict.stamps and stamp in simulation.stamps)

        try:
            wait_until(
                lambda: strict.backend == simulation.backend == "oracle_sim"
                and arrays.get_subscription_count() == 2
            )
            send(1)
            with self.assertRaises(RuntimeError):
                strict.detect(frame(1.0))
            self.assertEqual(simulation.detect(frame(1.0)), [])
            send(4, "oracle_sim")
            self.assertEqual(simulation.detect(frame(4.0))[0].box, [250, 250, 500, 750])
            with self.assertRaises(RuntimeError):
                strict.detect(frame(4.0))
            status.publish(String(data="AVAILABLE backend=yolo"))
            wait_until(lambda: strict.backend == simulation.backend == "yolo")
            with self.assertRaises(RuntimeError):
                simulation.detect(frame(1.0))
            send(2)
            self.assertEqual(strict.detect(frame(2.0)), [])
            send(5, "yolo")
            self.assertEqual(strict.detect(frame(5.0))[0].kind, "ladder")
            other = rclpy.create_node("om_ros_test_other_publisher")
            other_status = other.create_publisher(  # noqa: F841
                String, "/ultron/sim/perception/ladder_detector/status", qos
            )
            try:
                wait_until(
                    lambda: len(
                        nodes[0].get_publishers_info_by_topic("/ultron/sim/perception/ladder_detector/status")
                    )
                    == 2
                )
                with self.assertRaises(RuntimeError):
                    strict.detect(frame(2.0))
            finally:
                other.destroy_node()
            wait_until(
                lambda: len(
                    nodes[0].get_publishers_info_by_topic("/ultron/sim/perception/ladder_detector/status")
                )
                == 1
            )
            old_gid = strict.status_gid
            publisher.destroy_publisher(status)
            wait_until(
                lambda: not nodes[0].get_publishers_info_by_topic(
                    "/ultron/sim/perception/ladder_detector/status"
                )
            )
            with self.assertRaises(RuntimeError):
                strict.detect(frame(5.0))
            status = publisher.create_publisher(String, "/ultron/sim/perception/ladder_detector/status", qos)
            status.publish(String(data="AVAILABLE backend=yolo"))
            wait_until(lambda: strict.backend == "yolo" and strict.status_gid != old_gid)
            with self.assertRaises(RuntimeError):
                strict.detect(frame(5.0))
            status.publish(String(data="UNAVAILABLE backend=yolo: missing weights"))
            wait_until(lambda: strict.backend is None and simulation.backend is None)
            send(3)
            with self.assertRaises(RuntimeError):
                strict.detect(frame(3.0))
        finally:
            for node in nodes:
                node._om_ros_close()
                node._om_ros_close()
                self.assertFalse(node._om_ros_thread.is_alive())
            publisher.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
