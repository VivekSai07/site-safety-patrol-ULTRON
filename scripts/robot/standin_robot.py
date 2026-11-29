#!/usr/bin/env python3
"""Stand-in B2 on a saved map: the robot and its lidar, for trying dashboard goals with Nav2 without the robot.

  /cmd_vel  ->  a kinematic robot (x, y, yaw) on the saved map  ->  /scan_cloud (lidar_link), as the B2's lidar

Everything else is the real stack (scripts/robot/launch.sh, mode nav): lidar_odometry.py turns these clouds
into odom -> base_link, slam_toolbox localises on the saved map, the dashboard bridge's localisation gate and
goal checks run, Nav2 plans and controls. The clouds are rays cast against the saved map: occupied cells are
walls 2.5 m high, the floor is 0.70 m below the lidar (as on the B2), unknown cells are transparent.

Like the motion bridge, it drives only while /ultron/localization_state is VALID (at most 1 s old), at most
0.3 m/s and 0.5 rad/s, and stops when /cmd_vel is older than 0.3 s. It needs no enable: there is no hardware.
It logs its true pose next to TF map -> base_link (runs/robot/logs/standin_poses.csv) for comparison.

It PUBLISHES A LIDAR TOPIC, so it refuses to run on the robot's network: ROS_LOCALHOST_ONLY=1 and a
ROS_DOMAIN_ID other than 0 are required (scripts/navigation.sh --standin sets up both).
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np

LIDAR_HEIGHT = 0.70       # m above the floor (B2 recording all_20261128_214907: 0.70)
WALL_HEIGHT = 2.5         # m: occupied cells are walls this tall
RINGS = np.radians(np.linspace(-40.0, 15.0, 32))
AZIMUTHS = np.radians(np.arange(-180.0, 180.0, 0.5))
MAX_RANGE, STEP = 20.0, 0.025
MAX_LINEAR, MAX_YAW, CMD_TIMEOUT, LOC_TIMEOUT = 0.3, 0.5, 0.3, 1.0


def load_map(prefix):
    """Occupied mask (rows from the bottom, OccupancyGrid order), resolution and origin of a map_saver map."""
    import yaml
    from PIL import Image
    meta = yaml.safe_load(Path(prefix + '.yaml').read_text())
    image = np.array(Image.open(Path(prefix + '.yaml').parent / meta['image']).convert('L'))
    occupied = (image <= 50)[::-1]  # map_saver trinary: 0 = occupied, 254 = free, 205 = unknown
    return occupied, float(meta['resolution']), np.array(meta['origin'][:2], dtype=float)


def wall_ranges(occupied, resolution, origin, x, y, yaw):
    """Distance along each azimuth (robot frame) to the first occupied cell, inf if none within MAX_RANGE."""
    steps = np.arange(0.3, MAX_RANGE, STEP)
    angles = AZIMUTHS + yaw
    px = x + np.outer(np.cos(angles), steps)
    py = y + np.outer(np.sin(angles), steps)
    cols = np.floor((px - origin[0]) / resolution).astype(int)
    rows = np.floor((py - origin[1]) / resolution).astype(int)
    h, w = occupied.shape
    inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    hit = np.zeros_like(inside)
    hit[inside] = occupied[rows[inside], cols[inside]]
    first = hit.argmax(axis=1)
    return np.where(hit.any(axis=1), steps[first], np.inf)


def cloud_points(walls, rng):
    """Lidar-frame points (N, 3): each ring/azimuth ray hits the wall, the floor or nothing."""
    tan = np.tan(RINGS)[:, None]
    floor = np.where(tan < 0, LIDAR_HEIGHT / np.maximum(-tan, 1e-9), np.inf)       # (rings, 1)
    wall_z = walls[None, :] * tan                                                   # (rings, azimuths)
    wall_ok = np.isfinite(walls)[None, :] & (wall_z > -LIDAR_HEIGHT) & (wall_z < WALL_HEIGHT - LIDAR_HEIGHT)
    d = np.where(wall_ok & (walls[None, :] < floor), walls[None, :], np.broadcast_to(floor, wall_z.shape))
    ok = np.isfinite(d) & (d < MAX_RANGE)
    ring_index, az_index = np.nonzero(ok)
    dist = d[ok] + rng.normal(0.0, 0.01, ok.sum())  # horizontal distance to the hit
    el, az = RINGS[ring_index], AZIMUTHS[az_index]
    return np.column_stack((dist * np.cos(az), dist * np.sin(az), dist * np.tan(el))).astype(np.float32)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--map', required=True, help='saved map prefix (map.yaml / map.pgm), e.g. runs/maps/X/map')
    parser.add_argument('--pose', default='0.0,0.0,0.0', help='x,y,yaw of the robot in the map at the start')
    parser.add_argument('--cloud', default='/scan_cloud')
    parser.add_argument('--frame', default='lidar_link')
    parser.add_argument('--rate', type=float, default=10.0)
    parser.add_argument('--log', default='')
    args = parser.parse_args(argv)
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        sys.exit('REFUSING: the stand-in publishes a lidar topic; it needs ROS_LOCALHOST_ONLY=1 and a '
                 'ROS_DOMAIN_ID other than 0 (never the robot network)')

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    occupied, resolution, origin = load_map(args.map)
    x, y, yaw = (float(v) for v in args.pose.split(','))
    rclpy.init()
    node = Node('ultron_standin_robot')
    pub = node.create_publisher(PointCloud2, args.cloud, 5)
    state = {'cmd': (0.0, 0.0, 0.0), 'cmd_t': -1e9, 'loc_valid': False, 'loc_t': -1e9, 'loc': 'none yet'}

    def on_cmd(msg):
        state['cmd'], state['cmd_t'] = (msg.linear.x, msg.linear.y, msg.angular.z), time.monotonic()

    def on_loc(msg):
        try:
            data = json.loads(msg.data)
            state['loc_valid'], state['loc'] = data.get('state') == 'VALID', data.get('state', '?')
        except ValueError:
            state['loc_valid'], state['loc'] = False, 'unreadable'
        state['loc_t'] = time.monotonic()

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    node.create_subscription(String, '/ultron/localization_state', on_loc, latched)
    tf = Buffer()
    TransformListener(tf, node)
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
    rng = np.random.default_rng(0)
    log = open(args.log, 'w') if args.log else None
    if log:
        log.write('t,true_x,true_y,true_yaw,est_x,est_y,est_yaw,localization,moving\n')
    pose = [x, y, yaw]
    last = time.monotonic()
    last_log = 0.0
    moving = False

    def step():
        nonlocal last, last_log, moving
        now = time.monotonic()
        dt, last = min(now - last, 0.2), now
        vx, vy, wz = state['cmd']
        go = now - state['cmd_t'] < CMD_TIMEOUT and state['loc_valid'] and now - state['loc_t'] < LOC_TIMEOUT
        if go:
            speed = math.hypot(vx, vy)
            if speed > MAX_LINEAR:
                vx, vy = vx * MAX_LINEAR / speed, vy * MAX_LINEAR / speed
            wz = max(-MAX_YAW, min(MAX_YAW, wz))
            c, s = math.cos(pose[2]), math.sin(pose[2])
            nx, ny = pose[0] + (c * vx - s * vy) * dt, pose[1] + (s * vx + c * vy) * dt
            col = int(math.floor((nx - origin[0]) / resolution))
            row = int(math.floor((ny - origin[1]) / resolution))
            blocked = 0 <= row < occupied.shape[0] and 0 <= col < occupied.shape[1] and occupied[row, col]
            if not blocked:  # the stand-in does not walk through walls
                pose[0], pose[1] = nx, ny
            pose[2] = math.atan2(math.sin(pose[2] + wz * dt), math.cos(pose[2] + wz * dt))
        if go != moving:
            node.get_logger().info(('driving' if go else 'standing') + f" (localization {state['loc']})")
            moving = go
        points = cloud_points(wall_ranges(occupied, resolution, origin, *pose), rng)
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = node.get_clock().now().to_msg(), args.frame
        msg.height, msg.width, msg.fields = 1, len(points), fields
        msg.is_bigendian, msg.point_step, msg.row_step, msg.is_dense = False, 12, 12 * len(points), True
        msg.data = points.tobytes()
        pub.publish(msg)
        if log and now - last_log >= 1.0:
            last_log = now
            est = ['', '', '']
            try:
                t = tf.lookup_transform('map', 'base_link', rclpy.time.Time())
                q = t.transform.rotation
                est = [f'{t.transform.translation.x:.3f}', f'{t.transform.translation.y:.3f}',
                       f'{math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)):.3f}']
            except Exception:
                pass
            log.write(f"{time.time():.2f},{pose[0]:.3f},{pose[1]:.3f},{pose[2]:.3f},{','.join(est)},"
                      f"{state['loc']},{int(go)}\n")
            log.flush()

    node.create_timer(1.0 / args.rate, step)
    node.get_logger().info(f'stand-in B2 at ({x:.2f}, {y:.2f}, {yaw:.2f}) on {args.map}; publishing {args.cloud}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
