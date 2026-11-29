#!/usr/bin/env python3
"""Stand-in for the B2's sensor drivers, to rehearse the robot bring-up without the robot.

Publishes what the hall B2's drivers publish (same topics, types, sizes, encodings and sensor QoS):
colour 1280x720 rgb8 and depth 848x480 16UC1 at 15 Hz with their camera_info, /scan_cloud at 5 Hz
and /imu/data at 50 Hz. The colour image is `--image FILE` if given (so the detector has something
to find), else a moving test pattern; the depth is a flat wall at 2.5 m. Simulation data only.

    python3 fake_drivers.py [--image photo.jpg] [--seconds 0]

Run it in the relay image (rclpy, numpy), on the host network and host IPC like a host process:
see standin/README.md.
"""
import argparse
from array import array

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField

COLOR, DEPTH = (720, 1280), (480, 848)


def camera_info(shape, frame, focal):
    info = CameraInfo()
    info.header.frame_id, info.height, info.width = frame, shape[0], shape[1]
    info.distortion_model, info.d = "plumb_bob", [0.0] * 5
    info.k = [focal, 0.0, shape[1] / 2, 0.0, focal, shape[0] / 2, 0.0, 0.0, 1.0]
    info.p = [focal, 0.0, shape[1] / 2, 0.0, 0.0, focal, shape[0] / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


class Drivers(Node):
    def __init__(self, picture):
        super().__init__("standin_drivers")
        make = lambda kind, topic: self.create_publisher(kind, topic, qos_profile_sensor_data)
        self.color, self.depth = make(Image, "/camera_depth/head/color/image_raw"), make(Image, "/camera_depth/head/depth/image_rect_raw")
        self.color_info, self.depth_info = make(CameraInfo, "/camera_depth/head/color/camera_info"), make(CameraInfo, "/camera_depth/head/depth/camera_info")
        self.cloud, self.imu = make(PointCloud2, "/scan_cloud"), make(Imu, "/imu/data")
        self.picture, self.count = picture, 0
        # array('B'): rclpy checks a bytes value element by element, which takes longer than a frame lasts
        self.wall = array("B", np.full(DEPTH, 2500, np.uint16).tobytes())
        angles = np.linspace(0, 2 * np.pi, 20000, endpoint=False)
        ring = np.stack([6 * np.cos(angles), 4 * np.sin(angles), np.random.default_rng(0).uniform(-0.6, 2.0, angles.size)], axis=1)
        self.points = array("B", ring.astype(np.float32).tobytes())
        self.create_timer(1 / 15, self.camera)
        self.create_timer(1 / 5, self.lidar)
        self.create_timer(1 / 50, self.inertial)

    def camera(self):
        stamp = self.get_clock().now().to_msg()
        if self.picture is not None:
            pixels = self.picture
        else:
            pixels = np.zeros(COLOR + (3,), np.uint8)
            pixels[:, :, 0] = (np.arange(COLOR[1]) + 8 * self.count) % 256
            pixels[:, :, 1] = (np.arange(COLOR[0])[:, None] * 2) % 256
        self.count += 1
        for publisher, info_publisher, frame, shape, encoding, step, data, focal in (
                (self.color, self.color_info, "head_color_optical_frame", COLOR, "rgb8", COLOR[1] * 3, array("B", pixels.tobytes()), 640.0),
                (self.depth, self.depth_info, "head_depth_optical_frame", DEPTH, "16UC1", DEPTH[1] * 2, self.wall, 425.0)):
            image = Image()
            image.header.stamp, image.header.frame_id = stamp, frame
            image.height, image.width, image.encoding, image.step, image.data = shape[0], shape[1], encoding, step, data
            info = camera_info(shape, frame, focal)
            info.header.stamp = stamp
            publisher.publish(image)
            info_publisher.publish(info)

    def lidar(self):
        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = self.get_clock().now().to_msg(), "lidar_link"
        cloud.height, cloud.width, cloud.point_step, cloud.is_dense = 1, len(self.points) // 12, 12, True
        cloud.row_step = len(self.points)
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        cloud.data = self.points
        self.cloud.publish(cloud)

    def inertial(self):
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = self.get_clock().now().to_msg(), "imu_link"
        imu.orientation.w, imu.linear_acceleration.z = 1.0, 9.81
        self.imu.publish(imu)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--image", help="picture published as the colour frame (resized to 1280x720)")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0: run until stopped)")
    args = parser.parse_args()
    picture = None
    if args.image:
        from PIL import Image as Picture
        picture = np.asarray(Picture.open(args.image).convert("RGB").resize((COLOR[1], COLOR[0])), np.uint8)
    rclpy.init()
    node = Drivers(picture)
    node.get_logger().info("stand-in drivers publishing camera, depth, lidar and IMU (simulation data)")
    try:
        if args.seconds:
            end = node.get_clock().now().nanoseconds + int(args.seconds * 1e9)
            while rclpy.ok() and node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(node, timeout_sec=0.1)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
