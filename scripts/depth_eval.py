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

MAX_TURN_RATE = 0.3     # rad/s: faster turning frames stay out of the extrinsic fit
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
    from collections import deque
    scans = deque(maxlen=4)  # (header stamp, connection, raw) of the latest scans, deserialised on demand
    pending = deque()  # colour frames waiting for the scan after them (bounded below)
    color_info = depth_info = None
    rotation, translation = np.eye(3), np.zeros(3)
    depths = deque(maxlen=6)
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
        has_scans = any(c.topic == bagmod.SCAN for c in reader.connections)
        for connection, _, raw in reader.messages([c for c in reader.connections if c.topic in wanted]):
            topic = connection.topic
            if topic == bagmod.SCAN:
                message = store.deserialize_cdr(raw, connection.msgtype)
                scans.append((_stamp(message.header), connection, raw))
                while pending and finish(pending[0]):
                    yield pending.popleft()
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
                while len(pending) > (8 if has_scans else 0):  # no lidar in this bag, or it stalled
                    finish(pending[0], force=True)
                    yield pending.popleft()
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


def box_polygon(box):
    x0, y0, x1, y1 = box
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def outline_mask(shape, outline):
    """Boolean mask of a polygon in thousandths of the image, at `shape`."""
    import cv2
    h, w = shape
    mask = np.zeros(shape, np.uint8)
    cv2.fillPoly(mask, [np.round(np.array(outline, float) * (w / 1000, h / 1000)).astype(np.int32)], 1)
    return mask.astype(bool)


# ---------------------------------------------------------------- lidar: scans, odometry, deskew
# Everything streams: one scan deserialised at a time, a deque of the last few, results to disk.

def iter_scans(bag_path):
    """Yield (header stamp, Nx3 float32 lidar frame, N absolute point times), one scan at a time."""
    from rosbags.rosbag2 import Reader
    store = bagmod._typestore()
    with Reader(Path(bag_path)) as reader:
        for connection, _, raw in reader.messages([c for c in reader.connections if c.topic == bagmod.SCAN]):
            message = store.deserialize_cdr(raw, connection.msgtype)
            cloud = np.frombuffer(message.data, np.uint8).reshape(-1, message.point_step)
            xyz = np.ascontiguousarray(cloud[:, :12]).view(np.float32).reshape(-1, 3)
            times = np.ascontiguousarray(cloud[:, 18:26]).view(np.float64).ravel()
            ok = np.isfinite(xyz).all(axis=1)
            reach = np.linalg.norm(xyz[:, :2], axis=1)
            ok &= (reach >= bagmod.LIDAR_MIN_RANGE) & (reach <= bagmod.LIDAR_MAX_RANGE)
            yield _stamp(message.header), xyz[ok].copy(), times[ok].copy()


class Trajectory:
    """Lidar odometry (KISS-ICP) over the scans, 4x4 poses at each scan's mid-sweep time, interpolated."""

    def __init__(self, times, poses):
        self.times, self.poses = np.asarray(times), np.asarray(poses)

    @classmethod
    def build(cls, bag_path, cache):
        if Path(cache).is_file():
            data = np.load(cache)
            return cls(data["times"], data["poses"])
        odometry = bagmod.LidarOdometry()
        times, poses = [], []
        for _, xyz, point_times in iter_scans(bag_path):
            odometry.update(xyz)
            times.append(float(np.median(point_times)))
            poses.append(odometry.matrix)
        np.savez(cache, times=np.array(times), poses=np.array(poses))
        return cls(times, poses)

    def at(self, t):
        """4x4 pose at time t."""
        import cv2
        i = int(np.clip(np.searchsorted(self.times, t) - 1, 0, len(self.times) - 2))
        a = float(np.clip((t - self.times[i]) / (self.times[i + 1] - self.times[i]), -1.0, 2.0))
        P0, P1 = self.poses[i], self.poses[i + 1]
        out = np.eye(4)
        rvec = cv2.Rodrigues(P0[:3, :3].T @ P1[:3, :3])[0].ravel()
        out[:3, :3] = P0[:3, :3] @ cv2.Rodrigues(rvec * a)[0]
        out[:3, 3] = P0[:3, 3] + a * (P1[:3, 3] - P0[:3, 3])
        return out


def deskew(window, trajectory, t, half=0.05):
    """One revolution of lidar points around time t (from the scans in `window`), moved into the
    lidar frame at t with the odometry pose at each point's own time (2 ms steps)."""
    xyz = [w[1][np.abs(w[2] - t) <= half] for w in window]
    times = [w[2][np.abs(w[2] - t) <= half] for w in window]
    xyz, times = np.concatenate(xyz).astype(float), np.concatenate(times)
    reference = np.linalg.inv(trajectory.at(t))
    bins = np.round((times - t) / 0.002).astype(int)
    out = np.empty_like(xyz)
    for b in np.unique(bins):
        sel = bins == b
        M = reference @ trajectory.at(t + b * 0.002)
        out[sel] = xyz[sel] @ M[:3, :3].T + M[:3, 3]
    return out.astype(np.float32)


def command_lidar(args):
    """Per bag: odometry, the deskewed sweep at every kept frame (<key>.lidar.npy) and a 5 cm voxel
    map of the scans within MAP_RADIUS of the robot (map.npy, odometry frame)."""
    from collections import deque
    MAP_RADIUS, VOXEL = 12.0, 0.05
    for bag_path in args.bags:
        folder = Path(args.out) / "cache" / Path(bag_path).name
        meta = json.loads((folder / "frames.json").read_text())
        trajectory = Trajectory.build(bag_path, folder / "trajectory.npz")
        wanted = sorted((f["stamp"], f["key"]) for f in meta["frames"])
        window, voxels, done = deque(maxlen=4), np.zeros((0, 3), np.int32), 0
        for k, scan in enumerate(iter_scans(bag_path)):
            window.append(scan)
            near = np.linalg.norm(scan[1][:, :2], axis=1) <= MAP_RADIUS
            pose = trajectory.poses[k]
            world = scan[1][near] @ pose[:3, :3].T.astype(np.float32) + pose[:3, 3].astype(np.float32)
            voxels = np.unique(np.concatenate([voxels, np.floor(world / VOXEL).astype(np.int32)]), axis=0)
            while wanted and scan[0] > wanted[0][0] + 0.1:
                stamp, key = wanted.pop(0)
                np.save(folder / f"{key}.lidar.npy", deskew(window, trajectory, stamp))
                done += 1
        np.save(folder / "map.npy", ((voxels + 0.5) * VOXEL).astype(np.float32))
        print(Path(bag_path).name, done, "sweeps,", len(voxels), "map voxels")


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


def fit_extrinsic(pairs, camera, iterations=40, log=print, max_depth=5.0):
    """T_cam_lidar by point-to-plane ICP with projective association: lidar points (deskewed to the
    image time) against the registered depth of whole frames. `pairs`: [(depth, lidar Nx3)]; depth
    pixels set to 0 (detected objects) take no part."""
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
            ok = np.isfinite(q).all(axis=1) & np.isfinite(n).all(axis=1) & (q[:, 2] < max_depth) & (q[:, 2] > 0.8)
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


def lidar_floor(points, tries=200, tol=0.03, seed=0):
    """(unit normal pointing up, height of the lidar over the floor) from a sweep, or None."""
    low = points[(points[:, 2] < -0.3) & (np.linalg.norm(points[:, :2], axis=1) < 8.0)]
    if len(low) < 200:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(tries):
        a = low[rng.choice(len(low), 3, replace=False)]
        n = np.cross(a[1] - a[0], a[2] - a[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if abs(n[2]) < 0.9:
            continue
        inliers = np.abs((low - a[0]) @ n) < tol
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < 100:
        return None
    q = low[best]
    centre = q.mean(axis=0)
    n = np.linalg.svd(q - centre)[2][2]
    n *= np.sign(n[2])
    return n, float(-(centre @ n))


def level_frame(normal, height):
    """T_base_lidar: base level on the floor straight below the lidar, x along the lidar's x."""
    z = normal / np.linalg.norm(normal)
    x = np.array([1.0, 0.0, 0.0]) - z[0] * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.stack([x, y, z])  # rows: base axes in lidar coordinates -> maps lidar to base
    T[:3, 3] = [0.0, 0.0, height]
    return T


def angles(R):
    """(roll, pitch, yaw) in degrees, R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return (math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(-math.asin(np.clip(R[2, 0], -1, 1))),
            math.degrees(math.atan2(R[1, 0], R[0, 0])))


def command_extrinsic(args):
    """Fit T_lidar_cam per bag (ICP of lidar sweeps onto whole depth frames), its spread over
    frame subsets, the lidar's floor (T_base_lidar) and the camera's own floor (lift.floor_plane) as
    a cross-check; write cache/<bag>/extrinsic.json and, with --mount, the camera mount config."""
    from ultron.pipeline.lift import floor_plane
    for bag_path in args.bags:
        folder = Path(args.out) / "cache" / Path(bag_path).name
        meta = json.loads((folder / "frames.json").read_text())
        camera = Calibration(meta["intrinsics"], meta["image_size"])
        trajectory = Trajectory.build(bag_path, folder / "trajectory.npz")
        pairs, floors, camera_floors, skipped = [], [], [], 0
        for f in meta["frames"]:
            sweep_file = folder / f"{f['key']}.lidar.npy"
            if not sweep_file.is_file():
                continue
            # The camera-lidar time offset is not modelled: only frames where the robot turns slowly.
            import cv2
            P0, P1 = trajectory.at(f["stamp"] - 0.05), trajectory.at(f["stamp"] + 0.05)
            if np.linalg.norm(cv2.Rodrigues(P0[:3, :3].T @ P1[:3, :3])[0]) / 0.1 > MAX_TURN_RATE:
                skipped += 1
                continue
            lidar = np.load(sweep_file).astype(float)
            depth = np.load(folder / f"{f['key']}.npz")["depth"].copy()
            for det in f["detections"]:  # the evaluated objects stay out of the fit
                depth[outline_mask(depth.shape, det["outline"] or box_polygon(det["box"]))] = 0.0
            floor = lidar_floor(lidar)
            if floor is not None:
                floors.append(floor)
            plane = floor_plane(depth, camera)
            if plane is not None:
                camera_floors.append(plane)
            pairs.append((depth, lidar))
        pairs = pairs[::max(1, len(pairs) // 120)]
        T_cam_lidar = fit_extrinsic(pairs, camera, log=lambda *a: None, max_depth=args.max_depth)
        rng = np.random.default_rng(1)
        subsets = []
        for _ in range(args.bootstrap):
            pick = rng.choice(len(pairs), max(8, len(pairs) // 4), replace=False)
            subsets.append(np.linalg.inv(fit_extrinsic([pairs[i] for i in pick], camera, iterations=30,
                                                       log=lambda *a: None, max_depth=args.max_depth)))
        T_lidar_cam = np.linalg.inv(T_cam_lidar)
        normals = np.array([n for n, _ in floors])
        heights = np.array([h for _, h in floors])
        normal = normals.mean(axis=0)
        T_base_lidar = level_frame(normal, float(np.median(heights)))
        T_base_cam = T_base_lidar @ T_lidar_cam
        # The camera's floor plane in its own frame, y = a x + b z + c: normal (a, -1, b) up is -y-ish.
        cam_normals, cam_heights = [], []
        for a, b, c in camera_floors:
            n = np.array([-a, 1.0, -b])  # points down in the camera (y down): up is -n
            n /= np.linalg.norm(n)
            cam_normals.append(-n)
            cam_heights.append(c * n[1])  # distance from the camera centre to the plane
        cam_normals, cam_heights = np.array(cam_normals), np.array(cam_heights)
        # predicted: base z axis expressed in the camera frame, camera height = T_base_cam z
        up_in_cam = T_base_cam[:3, :3].T @ np.array([0, 0, 1.0])
        tilt = [math.degrees(math.acos(np.clip(n @ up_in_cam, -1, 1))) for n in cam_normals]
        spread_t = np.std([S[:3, 3] for S in subsets], axis=0)
        spread_r = np.std([angles(S[:3, :3] @ np.linalg.inv(T_lidar_cam[:3, :3]))
                           for S in subsets], axis=0)
        lidar_tilts = [math.degrees(math.acos(np.clip(n @ normal / np.linalg.norm(normal), -1, 1))) for n in normals]
        report = dict(
            bag=str(bag_path), frames=len(pairs),
            T_cam_lidar=T_cam_lidar.round(5).tolist(), T_lidar_cam=T_lidar_cam.round(5).tolist(),
            camera_in_lidar_m=T_lidar_cam[:3, 3].round(4).tolist(),
            bootstrap_sd_translation_m=spread_t.round(4).tolist(), bootstrap_sd_rotation_deg=spread_r.round(3).tolist(),
            T_base_lidar=T_base_lidar.round(5).tolist(), lidar_height_m=round(float(np.median(heights)), 4),
            lidar_height_sd_m=round(float(np.std(heights)), 4), lidar_floor_tilt_sd_deg=round(float(np.std(lidar_tilts)), 3),
            lidar_floor_frames=len(floors),
            T_base_cam=T_base_cam.round(5).tolist(), camera_height_m=round(float(T_base_cam[2, 3]), 4),
            camera_rpy_deg_of_body=[round(v, 3) for v in angles(T_base_cam[:3, :3] @ R_NOMINAL)],
            frames_skipped_turning=skipped, max_depth=args.max_depth,
            camera_floor_frames=len(camera_floors),
            camera_floor_height_m=[round(float(np.median(cam_heights)), 4), round(float(np.std(cam_heights)), 4)],
            camera_floor_vs_mount_tilt_deg=[round(float(np.median(tilt)), 3), round(float(np.std(tilt)), 3)])
        (folder / f"extrinsic{args.tag}.json").write_text(json.dumps(report, indent=1))
        print(json.dumps({k: v for k, v in report.items() if not k.startswith("T_")}, indent=1))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", default=str(ROOT / "runs" / "depth_eval"))
    sub = parser.add_subparsers(dest="command", required=True)
    scan = sub.add_parser("scan")
    scan.add_argument("bags", nargs="+")
    scan.add_argument("--weights", default=str(Path.home() / "ultron-work" / "yoloe-11l-seg.pt"))
    scan.add_argument("--imgsz", type=int, default=640)
    scan.add_argument("--every", type=int, default=1, help="use every n-th colour frame")
    lidar = sub.add_parser("lidar")
    lidar.add_argument("bags", nargs="+")
    extrinsic = sub.add_parser("extrinsic")
    extrinsic.add_argument("bags", nargs="+")
    extrinsic.add_argument("--bootstrap", type=int, default=8)
    extrinsic.add_argument("--max-depth", type=float, default=5.0, help="depth pixels used by the fit (m)")
    extrinsic.add_argument("--tag", default="", help="suffix of the output file")
    args = parser.parse_args()
    {"scan": command_scan, "lidar": command_lidar, "extrinsic": command_extrinsic}[args.command](args)


if __name__ == "__main__":
    main()
