#!/usr/bin/env python3
"""The robot's colour and depth camera on the dashboard when the pipeline is not running (no OpenAI key).

  /camera_depth/head/color/image_raw        ->  dashboard camera front_rgb    (JPEG)
  /camera_depth/head/depth/image_rect_raw   ->  dashboard camera front_depth  (colour-mapped JPEG)

Posts the newest frame of each at most `--rate` times a second to the dashboard's running mission. Read-only
towards the robot: it only subscribes. With the pipeline running, the pipeline sends front_rgb itself, so
scripts/robot/launch.sh starts this with `--cameras front_depth` only.
"""
import argparse
import json
from pathlib import Path
import sys
import threading
import time
import urllib.request

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from ultron.dashboard.replay import depth_array_jpeg  # noqa: E402


def image_array(msg):
    """sensor_msgs/Image -> (array, kind): colour as RGB uint8, depth in metres float32."""
    data = np.frombuffer(msg.data, np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        rgb = data.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return (rgb[..., ::-1] if msg.encoding == 'bgr8' else rgb), 'color'
    if msg.encoding in ('16UC1', 'mono16'):
        depth = data.view('>u2' if msg.is_bigendian else '<u2').reshape(msg.height, msg.step // 2)[:, :msg.width]
        return depth.astype(np.float32) / 1000.0, 'depth'
    if msg.encoding == '32FC1':
        return data.view(np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width], 'depth'
    raise ValueError(f'unsupported encoding {msg.encoding}')


def jpeg(rgb):
    import io
    from PIL import Image
    out = io.BytesIO()
    Image.fromarray(np.ascontiguousarray(rgb)).save(out, 'JPEG', quality=75)
    return out.getvalue()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--dashboard', default='http://127.0.0.1:8000')
    parser.add_argument('--color', default='/camera_depth/head/color/image_raw')
    parser.add_argument('--depth', default='/camera_depth/head/depth/image_rect_raw')
    parser.add_argument('--rate', type=float, default=5.0, help='frames per second per camera, at most')
    parser.add_argument('--width', type=int, default=640, help='frames wider than this are scaled down')
    parser.add_argument('--cameras', nargs='+', choices=['front_rgb', 'front_depth'], default=['front_rgb', 'front_depth'])
    args = parser.parse_args(argv)
    url = args.dashboard.rstrip('/')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node('ultron_camera_frames')
    newest = {}             # camera -> newest message, picked up by the sender thread
    lock = threading.Lock()
    for topic, camera in ((args.color, 'front_rgb'), (args.depth, 'front_depth')):
        if camera not in args.cameras:
            continue
        def keep(msg, camera=camera):
            with lock:
                newest[camera] = msg
        node.create_subscription(Image, topic, keep, qos_profile_sensor_data)

    def mission():
        with urllib.request.urlopen(url + '/api/live', timeout=2) as response:
            m = json.load(response).get('mission')
        return m['id'] if m and m.get('status') == 'RUNNING' else None

    def send():
        sent, failures = {}, 0
        while rclpy.ok():
            time.sleep(1.0 / args.rate)
            with lock:
                todo = dict(newest)
                newest.clear()
            if not todo:
                continue
            try:
                mid = mission()
                if mid is None:
                    continue
                for camera, msg in todo.items():
                    array, kind = image_array(msg)
                    step = max(1, array.shape[1] // args.width)
                    array = array[::step, ::step]
                    body = jpeg(array) if kind == 'color' else depth_array_jpeg(array)
                    request = urllib.request.Request(f'{url}/api/missions/{mid}/frames/{camera}', data=body,
                                                     headers={'Content-Type': 'image/jpeg'})
                    urllib.request.urlopen(request, timeout=3).close()
                    sent[camera] = sent.get(camera, 0) + 1
                failures = 0
            except Exception as error:  # noqa: BLE001 - keep going; the dashboard may restart
                failures += 1
                if failures in (1, 10, 100):
                    node.get_logger().warning(f'frames not sent: {error}')

    threading.Thread(target=send, daemon=True).start()
    node.get_logger().info(f'{args.color} and {args.depth} -> {url} (front_rgb, front_depth)')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
