#!/usr/bin/env python3
"""Evaluate `ultron.pipeline.depth_points` on real B2 recordings against the lidar.

Stages (each writes under --out, default runs/depth_eval):

    scan BAG...      run the detector (YOLOE, imgsz 640) over the colour frames; keep frames with a
                     ladder (colour JPEG, registered depth, the lidar scan nearest in time) and every
                     CALIB_EVERY-th frame for the camera-lidar fit
    extrinsic        fit T_cam_lidar (the recordings carry none): rigid ICP of the lidar scans onto
                     the depth clouds of whole frames (walls and floor), from the nominal mount
    label            the labelled set: per ladder detection the lidar points inside the outline,
                     their robust range and standing/lying, written to labels.json
    eval             run depth_points on every labelled detection, compare with the lidar, write
                     results.json, a summary and pictures of the worst cases

Needs `rosbags` and `ultralytics` (scan only); run with the venv that has them, PYTHONPATH=src.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from ultron.protocol import bag as bagmod  # noqa: E402
from ultron.protocol.lidar import Calibration  # noqa: E402

CALIB_EVERY = 15        # colour frames: one of these per half second goes to the extrinsic fit
MAX_SCAN_GAP = 0.06     # seconds between image and scan header stamps (scans come at 10 Hz)


def _scan_xyz(message):
    points = bagmod._scan_points(message)
    points = points[np.isfinite(points).all(axis=1)]
    reach = np.linalg.norm(points[:, :2], axis=1)
    return points[(reach >= bagmod.LIDAR_MIN_RANGE) & (reach <= bagmod.LIDAR_MAX_RANGE)]


def _stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def read_bag(path, every=1):
    """Yield dicts (stamp, rgb HxWx3, depth registered metres, scan Nx3 lidar frame or None,
    scan_gap seconds, camera Calibration) for every `every`-th colour frame, paired by header stamp."""
    from rosbags.rosbag2 import Reader
    store = bagmod._typestore()
    wanted = (bagmod.COLOR, bagmod.DEPTH, bagmod.COLOR_INFO, bagmod.DEPTH_INFO, bagmod.DEPTH_TO_COLOR, bagmod.SCAN)
    scans = []  # (header stamp, connection, raw), deserialised on demand
    pending = []  # colour frames waiting for the scan after them
    color_info = depth_info = None
    rotation, translation = np.eye(3), np.zeros(3)
    depths = []
    count = 0

    def finish(item, force=False):
        stamp = item["stamp"]
        if not force and (not scans or scans[-1][0] < stamp):
            return False
        best = min(scans, key=lambda s: abs(s[0] - stamp)) if scans else None
        if best is not None:
            message = store.deserialize_cdr(best[2], best[1].msgtype)
            item["scan"], item["scan_gap"] = _scan_xyz(message), best[0] - stamp
        else:
            item["scan"], item["scan_gap"] = None, None
        return True

    with Reader(Path(path)) as reader:
        for connection, _, raw in reader.messages([c for c in reader.connections if c.topic in wanted]):
            topic = connection.topic
            if topic == bagmod.SCAN:
                message = store.deserialize_cdr(raw, connection.msgtype)
                scans.append((_stamp(message.header), connection, raw))
                scans = scans[-4:]
                while pending and finish(pending[0]):
                    yield pending.pop(0)
                continue
            if topic in (bagmod.COLOR_INFO, bagmod.DEPTH_INFO):
                if (color_info if topic == bagmod.COLOR_INFO else depth_info) is None:
                    message = store.deserialize_cdr(raw, connection.msgtype)
                    if topic == bagmod.COLOR_INFO:
                        color_info = message
                    else:
                        depth_info = message
                continue
            message = store.deserialize_cdr(raw, connection.msgtype)
            if topic == bagmod.DEPTH_TO_COLOR:
                rotation = np.asarray(message.rotation).reshape(3, 3, order="F")
                translation = np.asarray(message.translation)
            elif topic == bagmod.DEPTH:
                millimetres = np.frombuffer(message.data, np.uint16).reshape(message.height, message.width)
                depths.append((_stamp(message.header), millimetres.astype(np.float32) / 1000))
                depths = depths[-6:]
            elif topic == bagmod.COLOR:
                count += 1
                if count % every or color_info is None or depth_info is None:
                    continue
                stamp = _stamp(message.header)
                match = [d for s, d in depths if abs(s - stamp) < 0.005]
                if not match:
                    continue
                pixels = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
                pixels = pixels[:, :message.width * 3].reshape(message.height, message.width, 3)
                if message.encoding == "bgr8":
                    pixels = pixels[:, :, ::-1]
                registered = bagmod.register_depth(match[0], bagmod._intrinsics(depth_info), bagmod._intrinsics(color_info),
                                                   (message.width, message.height), rotation, translation)
                camera = Calibration(bagmod._intrinsics(color_info), (message.width, message.height))
                pending.append(dict(index=count, stamp=stamp, rgb=np.ascontiguousarray(pixels), depth=registered,
                                    camera=camera))
        for item in pending:
            finish(item, force=True)
            yield item


def command_scan(args):
    from PIL import Image
    from ultron.pipeline.detect import YoloDetector
    from ultron.protocol.frames import Frame
    out = Path(args.out)
    for bag_path in args.bags:
        name = Path(bag_path).name
        folder = out / "cache" / name
        folder.mkdir(parents=True, exist_ok=True)
        detector = YoloDetector(args.weights, imgsz=args.imgsz, guard=False)
        records = []
        for item in read_bag(bag_path, args.every):
            frame = Frame(Image.fromarray(item["rgb"]), name=f"{name}-{item['index']:05}", stamp=item["stamp"],
                          depth=item["depth"], camera=item["camera"])
            found = [d for d in detector.detect(frame) if d.kind == "ladder"]
            calib = item["index"] % CALIB_EVERY == 0
            if not found and not calib:
                continue
            key = f"{item['index']:05}"
            frame.image.save(folder / f"{key}.jpg", quality=92)
            np.savez_compressed(folder / f"{key}.npz", depth=item["depth"].astype(np.float32),
                                scan=item["scan"] if item["scan"] is not None else np.zeros((0, 3), np.float32))
            records.append(dict(key=key, stamp=item["stamp"], scan_gap=item["scan_gap"], calib=calib,
                                detections=[dict(box=d.box, score=round(d.score, 3), track=d.track, outline=d.outline)
                                            for d in found]))
            if found:
                print(name, key, [(round(d.score, 2), d.track, d.box) for d in found], flush=True)
        camera = item["camera"]
        (folder / "frames.json").write_text(json.dumps(dict(
            bag=str(bag_path), intrinsics=[camera.fx, camera.fy, camera.cx, camera.cy],
            image_size=[camera.width, camera.height], frames=records), indent=1))
        print(name, len(records), "frames kept,", sum(bool(r["detections"]) for r in records), "with ladders")


# ---------------------------------------------------------------- lidar: scans, odometry, deskew

def load_scans(bag_path):
    """All scans of the bag: list of (header stamp, Nx3 float32 lidar frame, N absolute point times)."""
    from rosbags.rosbag2 import Reader
    store = bagmod._typestore()
    scans = []
    with Reader(Path(bag_path)) as reader:
        for connection, _, raw in reader.messages([c for c in reader.connections if c.topic == bagmod.SCAN]):
            message = store.deserialize_cdr(raw, connection.msgtype)
            cloud = np.frombuffer(message.data, np.uint8).reshape(-1, message.point_step)
            xyz = np.ascontiguousarray(cloud[:, :12]).view(np.float32).reshape(-1, 3)
            times = np.ascontiguousarray(cloud[:, 18:26]).view(np.float64).ravel()
            ok = np.isfinite(xyz).all(axis=1)
            reach = np.linalg.norm(xyz[:, :2], axis=1)
            ok &= (reach >= bagmod.LIDAR_MIN_RANGE) & (reach <= bagmod.LIDAR_MAX_RANGE)
            scans.append((_stamp(message.header), xyz[ok], times[ok]))
    return scans


class Trajectory:
    """Lidar odometry (KISS-ICP) over the scans, 4x4 poses at each scan's mid-sweep time, interpolated."""

    def __init__(self, scans, cache=None):
        if cache is not None and Path(cache).is_file():
            data = np.load(cache)
            self.times, self.poses = data["times"], data["poses"]
            return
        odometry = bagmod.LidarOdometry()
        times, poses = [], []
        for stamp, xyz, point_times in scans:
            odometry.update(xyz)
            times.append(float(np.median(point_times)))
            poses.append(odometry.matrix)
        self.times, self.poses = np.array(times), np.array(poses)
        if cache is not None:
            np.savez(cache, times=self.times, poses=self.poses)

    def at(self, t):
        """4x4 pose at time(s) t: array (..., 4, 4)."""
        import cv2
        t = np.atleast_1d(np.asarray(t, dtype=float))
        i = np.clip(np.searchsorted(self.times, t) - 1, 0, len(self.times) - 2)
        a = np.clip((t - self.times[i]) / (self.times[i + 1] - self.times[i]), -1.0, 2.0)
        out = np.empty((len(t), 4, 4))
        out[:] = np.eye(4)
        # one relative rotation per segment, scaled by the fraction a
        for k in np.unique(i):
            P0, P1 = self.poses[k], self.poses[k + 1]
            rvec = cv2.Rodrigues(P0[:3, :3].T @ P1[:3, :3])[0].ravel()
            sel = i == k
            for j in np.nonzero(sel)[0]:
                out[j, :3, :3] = P0[:3, :3] @ cv2.Rodrigues(rvec * a[j])[0]
            out[sel, :3, 3] = P0[:3, 3] + a[sel, None] * (P1[:3, 3] - P0[:3, 3])
        return out


def sweep_at(scans, trajectory, t, half=0.05):
    """One revolution of lidar points around time t, deskewed into the lidar frame at t."""
    chunks = []
    for stamp, xyz, times in scans:
        if stamp > t + 0.2 or stamp < t - 0.3:
            continue
        near = np.abs(times - t) <= half
        if near.any():
            chunks.append((xyz[near].astype(float), times[near]))
    if not chunks:
        return np.zeros((0, 3))
    xyz = np.concatenate([c[0] for c in chunks])
    times = np.concatenate([c[1] for c in chunks])
    reference = np.linalg.inv(trajectory.at(t)[0])
    # bin point times to 2 ms: one pose per bin
    bins = np.round((times - t) / 0.002).astype(int)
    out = np.empty_like(xyz)
    for b in np.unique(bins):
        sel = bins == b
        M = reference @ trajectory.at(t + b * 0.002)[0]
        out[sel] = xyz[sel] @ M[:3, :3].T + M[:3, 3]
    return out


# ---------------------------------------------------------------- camera-lidar extrinsic

R_NOMINAL = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])  # camera looks along lidar +x
C_NOMINAL = np.array([0.25, 0.0, -0.15])  # camera centre in the lidar frame: a guess, the fit moves it


def depth_cloud(depth, camera):
    """HxWx3 camera-frame points of a registered depth image (lift.py's pixel convention), NaN where unmeasured."""
    h, w = depth.shape
    rows, cols = np.mgrid[0:h, 0:w]
    u = (cols + 0.5) * camera.width / w
    v = (rows + 0.5) * camera.height / h
    z = np.where(np.isfinite(depth) & (depth > 0.3), depth, np.nan)
    return np.stack([(u - camera.cx) / camera.fx * z, (v - camera.cy) / camera.fy * z, z], axis=-1)


def project(points, camera, shape):
    """(rows, cols, inside) of camera-frame points in a depth image of `shape`."""
    h, w = shape
    z = points[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = camera.fx * points[:, 0] / z + camera.cx
        v = camera.fy * points[:, 1] / z + camera.cy
    cols = np.floor(u * w / camera.width).astype(int)
    rows = np.floor(v * h / camera.height).astype(int)
    inside = (z > 0.3) & (cols >= 1) & (cols < w - 1) & (rows >= 1) & (rows < h - 1)
    return rows, cols, inside


def fit_extrinsic(pairs, camera, iterations=40, log=print):
    """T_cam_lidar by point-to-plane ICP with projective association: lidar points (deskewed to the
    image time) against the registered depth of whole frames. `pairs`: [(depth, lidar Nx3)]."""
    import cv2
    T = np.eye(4)
    T[:3, :3] = R_NOMINAL
    T[:3, 3] = -R_NOMINAL @ C_NOMINAL
    prepared = []
    for depth, lidar in pairs:
        cloud = depth_cloud(depth, camera)
        dx = cloud[1:-1, 2:] - cloud[1:-1, :-2]
        dy = cloud[2:, 1:-1] - cloud[:-2, 1:-1]
        normals = np.full_like(cloud, np.nan)
        n = np.cross(dx, dy)
        normals[1:-1, 1:-1] = n / np.linalg.norm(n, axis=-1, keepdims=True)
        prepared.append((cloud, normals, lidar))
    for it in range(iterations):
        gate = 0.5 if it < 10 else 0.2 if it < 20 else 0.1
        A, b, wsum, residuals = np.zeros((6, 6)), np.zeros(6), 0, []
        for cloud, normals, lidar in prepared:
            p = lidar @ T[:3, :3].T + T[:3, 3]
            rows, cols, inside = project(p, camera, cloud.shape[:2])
            p, rows, cols = p[inside], rows[inside], cols[inside]
            q, n = cloud[rows, cols], normals[rows, cols]
            ok = np.isfinite(q).all(axis=1) & np.isfinite(n).all(axis=1) & (q[:, 2] < 5.0) & (q[:, 2] > 0.8)
            p, q, n = p[ok], q[ok], n[ok]
            r = np.einsum("ij,ij->i", n, p - q)
            keep = (np.abs(r) < gate) & (np.linalg.norm(p - q, axis=1) < 3 * gate)
            p, n, r = p[keep], n[keep], r[keep]
            J = np.hstack([np.cross(p, n), n])
            w = 1.0 / np.maximum(1.0, np.abs(r) / 0.03)  # Huber at 3 cm
            A += (J * w[:, None]).T @ J
            b += (J * w[:, None]).T @ r
            residuals.append(r)
        step = -np.linalg.solve(A + 1e-6 * np.eye(6), b)
        dT = np.eye(4)
        dT[:3, :3] = cv2.Rodrigues(step[:3])[0]
        dT[:3, 3] = step[3:]
        T = dT @ T
        r = np.concatenate(residuals)
        if it % 5 == 4 or it == iterations - 1:
            log(f"icp {it}: gate {gate} points {r.size} median |r| {np.median(np.abs(r)):.4f} "
                f"step {np.linalg.norm(step[:3]):.5f} rad {np.linalg.norm(step[3:]):.4f} m")
    return T


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", default=str(ROOT / "runs" / "depth_eval"))
    sub = parser.add_subparsers(dest="command", required=True)
    scan = sub.add_parser("scan")
    scan.add_argument("bags", nargs="+")
    scan.add_argument("--weights", default=str(Path.home() / "ultron-work" / "yoloe-11l-seg.pt"))
    scan.add_argument("--imgsz", type=int, default=640)
    scan.add_argument("--every", type=int, default=1, help="use every n-th colour frame")
    args = parser.parse_args()
    {"scan": command_scan}[args.command](args)


if __name__ == "__main__":
    main()
