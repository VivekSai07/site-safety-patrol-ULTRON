"""Detections from the B2 ROS stack (ros2_ws `ladder_detector`) as a pipeline detector.

    python -m ultron.pipeline online --source relay:5600 --detector om_ros:/ultron/live/perception/ladder_detections

The ROS stack publishes `ultron_b2_interfaces/LadderDetectionArray` with boxes in pixels and the
colour image stamp in the header. The relay sends the same image as a `Frame` whose `stamp` is that
header stamp, so each frame is matched to the array with the nearest stamp. Identity (LAD ids) stays
with the `ObjectMap`: run the ROS tracker with `identity_backend:=objectmap`.

Simulation oracle detections (`is_oracle`) are ground truth, not perception, and are dropped unless
`oracle=1` is given (`om_ros:TOPIC,oracle=1`), for simulation tests only. The pipeline process
must share the ROS stack's ROS_DOMAIN_ID (live 0, sim 71, replay 72; topics under /ultron/<mode>).
"""
import bisect
import threading
import time

from .catalog import KINDS
from .types import Detection
from ..protocol.assess import clean_box

DEFAULT_TOPIC = "/ultron/live/perception/ladder_detections"


def to_detection(item):
    """One `LadderDetection` (message or object with the same fields) as a `Detection`, or None."""
    width, height = float(item.image_width or 0), float(item.image_height or 0)
    if width <= 0 or height <= 0:
        return None
    box = clean_box([1000 * item.bbox_x_min / width, 1000 * item.bbox_y_min / height,
                     1000 * item.bbox_x_max / width, 1000 * item.bbox_y_max / height])
    label = (item.label or "").strip().lower()
    kind = label if label in KINDS else "ladder" if "ladder" in label else None
    return Detection(kind, box, float(item.confidence)) if box and kind else None


class OmRosDetector:
    """Matches frames to `LadderDetectionArray`s by stamp. `accept` is fed by ROS or by tests."""

    def __init__(self, tolerance=0.05, wait=0.3, min_score=0.0, oracle=False, keep=200):
        self.tolerance, self.wait, self.min_score, self.oracle, self.keep = tolerance, wait, min_score, oracle, keep
        self.stamps, self.found = [], []
        self.changed = threading.Condition()
        self.dropped = {}

    def accept(self, array):
        stamp = array.header.stamp.sec + array.header.stamp.nanosec * 1e-9
        found = []
        for item in array.detections:
            if item.is_oracle and not self.oracle:
                self.dropped["oracle"] = self.dropped.get("oracle", 0) + 1
                continue
            detection = to_detection(item)
            if detection and detection.score >= self.min_score:
                found.append(detection)
        with self.changed:
            index = bisect.bisect(self.stamps, stamp)
            self.stamps.insert(index, stamp)
            self.found.insert(index, found)
            del self.stamps[:-self.keep], self.found[:-self.keep]
            self.changed.notify_all()

    def nearest(self, stamp):
        index = bisect.bisect(self.stamps, stamp)
        best = min((i for i in (index - 1, index) if 0 <= i < len(self.stamps)),
                   key=lambda i: abs(self.stamps[i] - stamp), default=None)
        return best if best is not None and abs(self.stamps[best] - stamp) <= self.tolerance else None

    def detect(self, frame):
        """The detections for this frame's image; none if the ROS detector did not answer in time."""
        deadline = time.monotonic() + self.wait
        with self.changed:
            while True:
                best = self.nearest(frame.stamp)
                remaining = deadline - time.monotonic()
                if best is not None or remaining <= 0:
                    break
                self.changed.wait(remaining)
            return list(self.found[best]) if best is not None else []


def subscribe(detector, topic=DEFAULT_TOPIC):
    """Feed `detector` from a ROS 2 topic in a background thread. Needs the sourced ros2_ws."""
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from ultron_b2_interfaces.msg import LadderDetectionArray
    except ImportError as error:
        raise RuntimeError("--detector om_ros needs ROS 2 and the built ros2_ws "
                           "(source ros2_ws/install/setup.bash)") from error
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("ultron_pipeline_om_ros_detector")
    node.create_subscription(LadderDetectionArray, topic, detector.accept, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True, name="om_ros").start()
    return node


def build(option):
    """`om_ros[:TOPIC][,oracle=1][,tolerance=S][,min_score=X]` -> subscribed `OmRosDetector`."""
    topic, *settings = (option or "").split(",")
    values = dict(setting.split("=", 1) for setting in settings if "=" in setting)
    detector = OmRosDetector(tolerance=float(values.get("tolerance", 0.05)),
                             min_score=float(values.get("min_score", 0.0)),
                             oracle=values.get("oracle", "0") in ("1", "true", "yes"))
    subscribe(detector, topic or DEFAULT_TOPIC)
    return detector
