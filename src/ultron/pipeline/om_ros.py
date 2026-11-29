"""Detections from the B2 ROS stack (ros2_ws `ladder_detector`) as a pipeline detector.

    python -m ultron.pipeline online --source relay:5600 --detector om_ros:/ultron/live/perception/ladder_detections

The ROS stack publishes `ultron_b2_interfaces/LadderDetectionArray` with boxes in pixels and the
colour image stamp in the header. When the relay and detector subscribe to the same colour topic,
the `Frame` has that stamp, so frames default to an exact stamp match. A nonzero tolerance permits potentially
different images to match and is only suitable for a separately verified source. Identity stays
with the `ObjectMap`: run the ROS tracker with `identity_backend:=objectmap`.

Simulation oracle detections (`is_oracle`) are ground truth, not perception, and are dropped unless
`oracle=1` is given on an `/ultron/sim/` topic, for simulation tests only. The pipeline process
must share the ROS stack's ROS_DOMAIN_ID (live 0, sim 71, replay 72; topics under /ultron/<mode>).
Arrays also require a matching available backend status, including arrays with no detections.
"""

import atexit
import bisect
import math
import threading
import time

from ..protocol.assess import clean_box
from .catalog import KINDS
from .types import Detection

DEFAULT_TOPIC = "/ultron/live/perception/ladder_detections"


def to_detection(item):
    """One `LadderDetection` (message or object with the same fields) as a `Detection`, or None."""
    try:
        width, height = float(item.image_width), float(item.image_height)
        score = float(item.confidence)
        coords = [
            float(item.bbox_x_min),
            float(item.bbox_y_min),
            float(item.bbox_x_max),
            float(item.bbox_y_max),
        ]
    except (TypeError, ValueError, OverflowError):
        return None
    if (
        not all(math.isfinite(v) for v in [width, height, score, *coords])
        or width <= 0
        or height <= 0
        or not 0 <= score <= 1
    ):
        return None
    box = clean_box(
        [1000 * (min(max(v, 0), limit) / limit) for v, limit in zip(coords, (width, height, width, height))]
    )
    label = (item.label or "").strip().lower()
    kind = (
        label
        if label in KINDS
        else "ladder"
        if "ladder" in label or label.startswith("oracle_sim:")
        else None
    )
    return Detection(kind, box, score) if box and kind else None


class OmRosDetector:
    """Matches frames to `LadderDetectionArray`s by stamp. `accept` is fed by ROS or by tests."""

    def __init__(self, tolerance=0.0, wait=0.3, min_score=0.0, oracle=False, keep=200):
        if not math.isfinite(tolerance) or tolerance < 0 or not math.isfinite(wait) or wait < 0:
            raise ValueError("tolerance and wait must be finite nonnegative seconds")
        if not math.isfinite(min_score) or not 0 <= min_score <= 1:
            raise ValueError("min_score must be between 0 and 1")
        if not isinstance(keep, int) or isinstance(keep, bool) or keep < 1:
            raise ValueError("keep must be a positive integer")
        self.tolerance, self.wait, self.min_score, self.oracle, self.keep = (
            tolerance,
            wait,
            min_score,
            oracle,
            keep,
        )
        self.stamps, self.found = [], []
        self.changed = threading.Condition()
        self.dropped = {}
        self.backend = None
        self.status_gid = None
        self.provenance_check = None

    def accept_status(self, message, publisher_gid=None):
        """Track the detector's latched status; discard buffered arrays on provenance changes."""
        backend = {
            "AVAILABLE backend=yolo": "yolo",
            "AVAILABLE backend=owlv2": "owlv2",
            "AVAILABLE backend=oracle_sim ORACLE (simulation ground truth, not learned perception)": "oracle_sim",
        }.get(message.data)
        with self.changed:
            if backend != self.backend or publisher_gid != self.status_gid:
                self.stamps.clear()
                self.found.clear()
            self.backend = backend
            self.status_gid = publisher_gid
            self.changed.notify_all()

    def accept(self, array, publisher_gid=None):
        stamp = array.header.stamp.sec + array.header.stamp.nanosec * 1e-9
        with self.changed:
            found, dropped_oracle = [], 0
            unusable = self.backend is None or (self.backend == "oracle_sim" and not self.oracle)
            for item in array.detections:
                item_backend = getattr(item, "backend", "").lower()
                is_oracle = (
                    item.is_oracle
                    or item_backend == "oracle_sim"
                    or (item.label or "").strip().lower().startswith("oracle_sim:")
                )
                if is_oracle and not self.oracle:
                    dropped_oracle += 1
                    unusable = True
                    continue
                if (
                    item_backend != self.backend
                    or bool(item.is_oracle) != (self.backend == "oracle_sim")
                    or is_oracle != (self.backend == "oracle_sim")
                ):
                    unusable = True
                    continue
                header = getattr(item, "header", None)
                if header is not None and (
                    header.stamp.sec != array.header.stamp.sec
                    or header.stamp.nanosec != array.header.stamp.nanosec
                ):
                    unusable = True
                    continue
                detection = to_detection(item)
                if not detection:
                    unusable = True
                else:
                    found.append((detection, (item.image_width, item.image_height)))
            if dropped_oracle:
                self.dropped["oracle"] = self.dropped.get("oracle", 0) + dropped_oracle
            index = bisect.bisect(self.stamps, stamp)
            self.stamps.insert(index, stamp)
            self.found.insert(index, (found, unusable, self.status_gid, publisher_gid))
            del self.stamps[: -self.keep], self.found[: -self.keep]
            self.changed.notify_all()

    def nearest(self, stamp):
        index = bisect.bisect(self.stamps, stamp)
        best = min(
            (i for i in (index - 1, index) if 0 <= i < len(self.stamps)),
            key=lambda i: abs(self.stamps[i] - stamp),
            default=None,
        )
        return best if best is not None and abs(self.stamps[best] - stamp) <= self.tolerance else None

    def detect(self, frame):
        """Return matched detections; raise if the detector did not provide usable evidence."""
        deadline = time.monotonic() + self.wait
        with self.changed:
            while True:
                best = self.nearest(frame.stamp)
                remaining = deadline - time.monotonic()
                if best is not None or remaining <= 0:
                    break
                self.changed.wait(remaining)
            if best is None:
                raise RuntimeError("om_ros: no detection array for this image before timeout")
            size = frame.image.size if frame.image is not None else None
            found, unusable, status_gid, publisher_gid = self.found[best]
            if self.provenance_check and not self.provenance_check(status_gid, publisher_gid):
                raise RuntimeError("om_ros: detector publisher provenance unavailable or ambiguous")
            if unusable or (size is not None and any(size != dimensions for _, dimensions in found)):
                raise RuntimeError("om_ros: unusable detections for this image")
            return [detection for detection, _ in found if detection.score >= self.min_score]


def subscribe(detector, topic=DEFAULT_TOPIC):
    """Feed `detector` from a ROS 2 topic in a background thread. Needs the sourced ros2_ws."""
    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from ultron_b2_interfaces.msg import LadderDetectionArray
    except ImportError as error:
        raise RuntimeError(
            "--detector om_ros needs ROS 2 and the built ros2_ws " "(source ros2_ws/install/setup.bash)"
        ) from error
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("ultron_pipeline_om_ros_detector")
    prefix, _, _ = topic.rpartition("/")
    status_topic = f"{prefix}/ladder_detector/status" if prefix else "ladder_detector/status"

    def provenance_check(status_gid, array_gid):
        statuses = node.get_publishers_info_by_topic(status_topic)
        arrays = node.get_publishers_info_by_topic(topic)
        if status_gid is None or array_gid is None or len(statuses) != 1 or len(arrays) != 1:
            return False
        status, array = statuses[0], arrays[0]
        return (
            bytes(status.endpoint_gid) == status_gid
            and bytes(array.endpoint_gid) == array_gid
            and (status.node_namespace, status.node_name) == (array.node_namespace, array.node_name)
        )

    def publisher_gid(name):
        publishers = node.get_publishers_info_by_topic(name)
        return bytes(publishers[0].endpoint_gid) if len(publishers) == 1 else None

    detector.provenance_check = provenance_check
    node.create_subscription(
        LadderDetectionArray, topic, lambda message: detector.accept(message, publisher_gid(topic)), 10
    )
    status_qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
    node.create_subscription(
        String,
        status_topic,
        lambda message: detector.accept_status(message, publisher_gid(status_topic)),
        status_qos,
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, daemon=True, name="om_ros")
    close_lock, closed = threading.Lock(), False

    def close():
        nonlocal closed
        with close_lock:
            if closed:
                return
            closed = True
            executor.shutdown(timeout_sec=2.0)
            if thread is not threading.current_thread():
                thread.join(timeout=2.0)
            node.destroy_node()
            atexit.unregister(close)

    node._om_ros_executor, node._om_ros_thread, node._om_ros_close = executor, thread, close
    thread.start()
    atexit.register(close)
    return node


def build(option):
    """`om_ros[:TOPIC][,oracle=1][,tolerance=S][,min_score=X]` -> subscribed `OmRosDetector`."""
    topic, *settings = (option or "").split(",")
    values = {}
    for setting in settings:
        key, sep, value = setting.partition("=")
        if not sep or key not in ("oracle", "tolerance", "min_score") or key in values:
            raise ValueError(f"invalid om_ros option: {setting!r}")
        values[key] = value
    oracle = values.get("oracle", "0").lower()
    if oracle not in ("0", "1", "false", "true", "no", "yes"):
        raise ValueError("oracle must be 0/1, false/true or no/yes")
    oracle = oracle in ("1", "true", "yes")
    topic = topic or DEFAULT_TOPIC
    if oracle and not topic.startswith("/ultron/sim/"):
        raise ValueError("oracle detections are allowed only on /ultron/sim/ topics")
    detector = OmRosDetector(
        tolerance=float(values.get("tolerance", 0.0)),
        min_score=float(values.get("min_score", 0.0)),
        oracle=oracle,
    )
    subscribe(detector, topic)
    return detector
