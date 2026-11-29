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
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from ultron.protocol import bag as bagmod  # noqa: E402
from ultron.protocol.lidar import Calibration  # noqa: E402

MAX_TURN_RATE = 0.3  # rad/s: faster turning frames stay out of the extrinsic fit
CALIB_EVERY = 15  # colour frames: one of these per half second goes to the extrinsic fit
MAX_SCAN_GAP = 0.06  # seconds between image and scan header stamps (scans come at 10 Hz)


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
    wanted = (
        bagmod.COLOR,
        bagmod.DEPTH,
        bagmod.COLOR_INFO,
        bagmod.DEPTH_INFO,
        bagmod.DEPTH_TO_COLOR,
        bagmod.SCAN,
    )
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
                pixels = pixels[:, : message.width * 3].reshape(message.height, message.width, 3)
                if message.encoding == "bgr8":
                    pixels = pixels[:, :, ::-1]
                registered = bagmod.register_depth(
                    match[0],
                    bagmod._intrinsics(depth_info),
                    bagmod._intrinsics(color_info),
                    (message.width, message.height),
                    rotation,
                    translation,
                )
                camera = Calibration(bagmod._intrinsics(color_info), (message.width, message.height))
                pending.append(
                    dict(
                        index=count,
                        stamp=stamp,
                        rgb=np.ascontiguousarray(pixels),
                        depth=registered,
                        camera=camera,
                    )
                )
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
            frame = Frame(
                Image.fromarray(item["rgb"]),
                name=f"{name}-{item['index']:05}",
                stamp=item["stamp"],
                depth=item["depth"],
                camera=item["camera"],
            )
            found = [d for d in detector.detect(frame) if d.kind == "ladder"]
            calib = item["index"] % CALIB_EVERY == 0
            if not found and not calib:
                continue
            key = f"{item['index']:05}"
            frame.image.save(folder / f"{key}.jpg", quality=92)
            np.savez_compressed(
                folder / f"{key}.npz",
                depth=item["depth"].astype(np.float32),
                scan=item["scan"] if item["scan"] is not None else np.zeros((0, 3), np.float32),
            )
            records.append(
                dict(
                    key=key,
                    stamp=item["stamp"],
                    scan_gap=item["scan_gap"],
                    calib=calib,
                    detections=[
                        dict(box=d.box, score=round(d.score, 3), track=d.track, outline=d.outline)
                        for d in found
                    ],
                )
            )
            if found:
                print(name, key, [(round(d.score, 2), d.track, d.box) for d in found], flush=True)
        camera = item["camera"]
        (folder / "frames.json").write_text(
            json.dumps(
                dict(
                    bag=str(bag_path),
                    intrinsics=[camera.fx, camera.fy, camera.cx, camera.cy],
                    image_size=[camera.width, camera.height],
                    frames=records,
                ),
                indent=1,
            )
        )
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
        # Deskewed with the per-point times, 0.2 m voxels: on the hall recording the same ladder seen
        # on the two passes moved 0.31 m with bag.LidarOdometry (0.3 m voxels, no deskew), 0.06 m here.
        from kiss_icp.config import KISSConfig
        from kiss_icp.kiss_icp import KissICP

        config = KISSConfig()
        config.data.min_range, config.data.max_range, config.data.deskew = (
            bagmod.LIDAR_MIN_RANGE,
            bagmod.LIDAR_MAX_RANGE,
            True,
        )
        config.mapping.voxel_size = 0.2
        odometry = KissICP(config)
        times, poses = [], []
        for _, xyz, point_times in iter_scans(bag_path):
            span = max(1e-6, point_times.max() - point_times.min())
            odometry.register_frame(xyz.astype(np.float64), (point_times - point_times.min()) / span)
            times.append(float(np.median(point_times)))
            poses.append(np.array(odometry.last_pose, dtype=np.float64))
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
        A, b, wsum, residuals = np.zeros((6, 6)), np.zeros(6), 0, []  # noqa: F841
        for cloud, normals, lidar in prepared:
            p = lidar @ T[:3, :3].T + T[:3, 3]
            rows, cols, inside = project(p, camera, cloud.shape[:2])
            p, rows, cols = p[inside], rows[inside], cols[inside]
            q, n = cloud[rows, cols], normals[rows, cols]
            ok = (
                np.isfinite(q).all(axis=1)
                & np.isfinite(n).all(axis=1)
                & (q[:, 2] < max_depth)
                & (q[:, 2] > 0.8)
            )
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
            log(
                f"icp {it}: gate {gate} points {r.size} median |r| {np.median(np.abs(r)):.4f} "
                f"step {np.linalg.norm(step[:3]):.5f} rad {np.linalg.norm(step[3:]):.4f} m"
            )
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
    n = np.linalg.svd(q - centre, full_matrices=False)[2][2]  # never the NxN U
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
    return (
        math.degrees(math.atan2(R[2, 1], R[2, 2])),
        math.degrees(-math.asin(np.clip(R[2, 0], -1, 1))),
        math.degrees(math.atan2(R[1, 0], R[0, 0])),
    )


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
        pairs = pairs[:: max(1, len(pairs) // 120)]
        T_cam_lidar = fit_extrinsic(pairs, camera, log=lambda *a: None, max_depth=args.max_depth)
        rng = np.random.default_rng(1)
        subsets = []
        for _ in range(args.bootstrap):
            pick = rng.choice(len(pairs), max(8, len(pairs) // 4), replace=False)
            subsets.append(
                np.linalg.inv(
                    fit_extrinsic(
                        [pairs[i] for i in pick],
                        camera,
                        iterations=30,
                        log=lambda *a: None,
                        max_depth=args.max_depth,
                    )
                )
            )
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
        spread_r = np.std([angles(S[:3, :3] @ np.linalg.inv(T_lidar_cam[:3, :3])) for S in subsets], axis=0)
        lidar_tilts = [
            math.degrees(math.acos(np.clip(n @ normal / np.linalg.norm(normal), -1, 1))) for n in normals
        ]
        report = dict(
            bag=str(bag_path),
            frames=len(pairs),
            T_cam_lidar=T_cam_lidar.round(5).tolist(),
            T_lidar_cam=T_lidar_cam.round(5).tolist(),
            camera_in_lidar_m=T_lidar_cam[:3, 3].round(4).tolist(),
            bootstrap_sd_translation_m=spread_t.round(4).tolist(),
            bootstrap_sd_rotation_deg=spread_r.round(3).tolist(),
            T_base_lidar=T_base_lidar.round(5).tolist(),
            lidar_height_m=round(float(np.median(heights)), 4),
            lidar_height_sd_m=round(float(np.std(heights)), 4),
            lidar_floor_tilt_sd_deg=round(float(np.std(lidar_tilts)), 3),
            lidar_floor_frames=len(floors),
            T_base_cam=T_base_cam.round(5).tolist(),
            camera_height_m=round(float(T_base_cam[2, 3]), 4),
            camera_rpy_deg_of_body=[round(v, 3) for v in angles(T_base_cam[:3, :3] @ R_NOMINAL)],
            frames_skipped_turning=skipped,
            max_depth=args.max_depth,
            camera_floor_frames=len(camera_floors),
            camera_floor_height_m=[
                round(float(np.median(cam_heights)), 4),
                round(float(np.std(cam_heights)), 4),
            ],
            camera_floor_vs_mount_tilt_deg=[round(float(np.median(tilt)), 3), round(float(np.std(tilt)), 3)],
        )
        (folder / f"extrinsic{args.tag}.json").write_text(json.dumps(report, indent=1))
        print(json.dumps({k: v for k, v in report.items() if not k.startswith("T_")}, indent=1))


# ---------------------------------------------------------------- reference: levelled lidar map

VOXEL = 0.05


def keys(points, voxel=VOXEL):
    """int64 keys of the voxels holding `points` (signed 20-bit per axis)."""
    v = np.floor(np.asarray(points) / voxel).astype(np.int64) + (1 << 19)
    return (v[:, 0] << 40) | (v[:, 1] << 20) | v[:, 2]


class VoxelSet:
    """Occupied voxels of a point set; `near(points, radius)` says which points lie within about
    `radius` (whole voxels) of one."""

    def __init__(self, points, voxel=VOXEL):
        self.voxel = voxel
        self.keys = np.unique(keys(points, voxel))

    def near(self, points, radius=0.1):
        if len(points) == 0 or len(self.keys) == 0:
            return np.zeros(len(points), bool)
        r = int(round(radius / self.voxel))
        base = np.floor(np.asarray(points) / self.voxel).astype(np.int64) + (1 << 19)
        found = np.zeros(len(points), bool)
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                for dz in range(-r, r + 1):
                    if dx * dx + dy * dy + dz * dz > r * r + 1:
                        continue
                    k = ((base[:, 0] + dx) << 40) | ((base[:, 1] + dy) << 20) | (base[:, 2] + dz)
                    i = np.clip(np.searchsorted(self.keys, k), 0, len(self.keys) - 1)
                    found |= self.keys[i] == k
        return found


def level_map(folder):
    """(T_level_odom, levelled map points): the odometry frame turned so the floor is z = 0."""
    M = np.load(folder / "map.npy").astype(float)
    trajectory = np.load(folder / "trajectory.npz")["poses"]
    # floor candidates: points well below the lidar near the path
    near = np.zeros(len(M), bool)
    for pose in trajectory[::10]:
        near |= np.linalg.norm(M[:, :2] - pose[:2, 3], axis=1) < 6.0
    low = M[near & (M[:, 2] < -0.3)]
    floor = lidar_floor(low - [0, 0, 0], tries=400, tol=0.04)
    T = level_frame(*floor)
    return T, M @ T[:3, :3].T + T[:3, 3]


# ---------------------------------------------------------------- labels: the lidar reference per detection

LADDERS = ROOT / "scripts" / "depth_eval_ladders.json"
LOCAL_WINDOW = 1.5  # seconds of scans either side of a frame in its local lidar model
FLOOR_CUT = 0.08  # metres over the levelled floor: lidar points above are objects


def load_extrinsic(folder):
    data = json.loads((folder / "extrinsic.json").read_text())
    return np.asarray(data["T_cam_lidar"], float)


def in_box(points, box):
    x0, x1, y0, y1 = box[:4]
    z0, z1 = (box[4], box[5]) if len(box) > 4 else (FLOOR_CUT, 3.0)
    return (
        (points[:, 0] > x0)
        & (points[:, 0] < x1)
        & (points[:, 1] > y0)
        & (points[:, 1] < y1)
        & (points[:, 2] > z0)
        & (points[:, 2] < z1)
    )


def command_label(args):
    """Per bag: for every ladder detection the lidar reference (scripts/depth_eval_ladders.json says
    which track is which physical ladder and gives its box in the levelled odometry frame).
    Writes cache/<bag>/<key>.ref.npz (camera-frame lidar points: the ladder's local model, the
    other structure, the current sweep) and labels.json (frame, box, track, ladder, standing/lying,
    lidar range, lidar points)."""
    from collections import deque

    config = json.loads(LADDERS.read_text())
    for bag_path in args.bags:
        name = Path(bag_path).name
        folder = Path(args.out) / "cache" / name
        spec = config[name]
        meta = json.loads((folder / "frames.json").read_text())
        camera = Calibration(meta["intrinsics"], meta["image_size"])
        trajectory = Trajectory.build(bag_path, folder / "trajectory.npz")
        T_level, _ = level_map(folder)
        T_cam_lidar = load_extrinsic(folder)
        frames = sorted(
            (f for f in meta["frames"] if f["detections"] and f["key"] not in spec.get("skip", [])),
            key=lambda f: f["stamp"],
        )
        window, labels = deque(), []
        for k, (stamp, xyz, times) in enumerate(iter_scans(bag_path)):
            window.append((float(np.median(times)), xyz, T_level @ trajectory.poses[k]))
            while window and window[0][0] < stamp - 2 * LOCAL_WINDOW - 0.5:
                window.popleft()
            while frames and stamp > frames[0]["stamp"] + LOCAL_WINDOW + 0.1:
                f = frames.pop(0)
                labels += label_frame(f, window, trajectory, T_level, T_cam_lidar, camera, spec, folder)
        (folder / "labels.json").write_text(json.dumps(labels, indent=1))
        print(
            name,
            len(labels),
            "labelled detections,",
            sum(l["lidar_range"] is not None for l in labels),
            "with a lidar range",
        )


CLUSTER_GAP = 0.4  # metres: a gap this large in range separates the ladder from what is behind it
MIN_CLUSTER = 10


def _in_outline(points_cam, camera, mask):
    """Which camera-frame points project inside the full-resolution `mask`."""
    ok = points_cam[:, 2] > 0.3
    with np.errstate(divide="ignore", invalid="ignore"):
        u = camera.fx * points_cam[:, 0] / points_cam[:, 2] + camera.cx
        v = camera.fy * points_cam[:, 1] / points_cam[:, 2] + camera.cy
    ok &= (u >= 0) & (u < camera.width) & (v >= 0) & (v < camera.height)
    idx = np.nonzero(ok)[0]
    ok[idx] = mask[v[idx].astype(int), u[idx].astype(int)]
    return ok


def _nearest_cluster(ranges):
    """(low, high) of the nearest group of at least MIN_CLUSTER ranges without a CLUSTER_GAP gap."""
    r = np.sort(ranges)
    groups = np.split(r, np.nonzero(np.diff(r) > CLUSTER_GAP)[0] + 1)
    groups = [g for g in groups if len(g) >= MIN_CLUSTER]
    return (float(groups[0][0]), float(groups[0][-1])) if groups else None


def label_frame(f, window, trajectory, T_level, T_cam_lidar, camera, spec, folder):
    """The lidar reference of one frame's ladder detections. The ladder's lidar points are the
    local lidar model (scans within LOCAL_WINDOW seconds, moved by the odometry to the frame time)
    that project inside the detector's outline, lie over the floor and inside the ladder's generous
    box (levelled odometry frame: keeps far walls out despite odometry drift), and form the nearest
    range cluster there. The depth camera takes no part. Its range is the median range of the
    current sweep's points among them."""
    t = f["stamp"]
    T_world_lidar = T_level @ trajectory.at(t)
    T_cam_world = T_cam_lidar @ np.linalg.inv(T_world_lidar)
    local = [
        xyz @ P[:3, :3].T.astype(np.float32) + P[:3, 3].astype(np.float32)
        for mid, xyz, P in window
        if abs(mid - t) <= LOCAL_WINDOW
    ]
    world = np.concatenate(local) if local else np.zeros((0, 3), np.float32)
    world = world[np.linalg.norm(world[:, :2] - T_world_lidar[:2, 3], axis=1) < 14.0]
    world = (np.unique(np.floor(world / 0.02).astype(np.int32), axis=0) + 0.5) * 0.02  # 2 cm
    cam = (world @ T_cam_world[:3, :3].T + T_cam_world[:3, 3]).astype(np.float32)
    sweep_file = folder / f"{f['key']}.lidar.npy"
    sweep = np.load(sweep_file).astype(float) if sweep_file.is_file() else np.zeros((0, 3))
    sweep_world = sweep @ T_world_lidar[:3, :3].T + T_world_lidar[:3, 3]
    sweep_cam = (sweep @ T_cam_lidar[:3, :3].T + T_cam_lidar[:3, 3]).astype(np.float32)
    out, saved = [], {}
    ladder_all = np.zeros(len(world), bool)
    for index, det in enumerate(f["detections"]):
        ladder = spec["tracks"].get(str(det["track"]))
        if ladder is None:
            continue
        box = spec["ladders"][ladder]["box"]
        polygon = det["outline"] or [
            [det["box"][0], det["box"][1]],
            [det["box"][2], det["box"][1]],
            [det["box"][2], det["box"][3]],
            [det["box"][0], det["box"][3]],
        ]
        mask = outline_mask((camera.height, camera.width), polygon)
        candidates = _in_outline(cam, camera, mask) & in_box(world, box)
        cluster = _nearest_cluster(cam[candidates, 2]) if candidates.sum() >= MIN_CLUSTER else None
        model = np.zeros(len(world), bool)
        lidar_range, visible = None, np.zeros((0, 3), np.float32)
        if cluster is not None:
            model = candidates & (cam[:, 2] >= cluster[0]) & (cam[:, 2] <= cluster[1])
            hits = _in_outline(sweep_cam, camera, mask) & in_box(sweep_world, box)
            hits &= (sweep_cam[:, 2] >= cluster[0]) & (sweep_cam[:, 2] <= cluster[1])
            visible = sweep_cam[hits]
            if len(visible) >= 5:
                lidar_range = float(np.median(visible[:, 2]))
        ladder_all |= model
        saved[f"ladder_{index}"] = cam[model]
        saved[f"visible_{index}"] = visible
        out.append(
            dict(
                bag=folder.name,
                key=f["key"],
                stamp=t,
                index=index,
                track=det["track"],
                ladder=ladder,
                box=det["box"],
                has_outline=bool(det["outline"]),
                score=det["score"],
                pose=spec["ladders"][ladder].get("pose", "standing"),
                lidar_range=None if lidar_range is None else round(lidar_range, 4),
                lidar_points=int(len(visible)),
                model_points=int(model.sum()),
            )
        )
    if out:
        saved["other"] = cam[~ladder_all]
        saved["T_world_cam"] = np.linalg.inv(T_cam_world)
        np.savez_compressed(folder / f"{f['key']}.ref.npz", **saved)
    return out


# ---------------------------------------------------------------- eval: depth methods against the lidar


def method_object_points(depth, det, camera, plane, kind="ladder"):
    from ultron.pipeline.depth_points import object_points

    found = object_points(depth, det["outline"] or det["box"], camera, kind, floor=plane)
    return found.points, found.weights, found.range, found.reason


def method_object_points_box(depth, det, camera, plane, kind="ladder"):
    from ultron.pipeline.depth_points import object_points

    found = object_points(depth, det["box"], camera, kind, floor=plane)
    return found.points, found.weights, found.range, found.reason


def method_legacy(depth, det, camera, plane, kind="ladder"):
    """lift.py before depth_points: outline range off the floor plane, footprint pixels (kind's
    extent, per-column band), no flying-pixel filter."""
    from ultron.pipeline import depth_points as D
    from ultron.pipeline.catalog import KINDS

    polygon = det["outline"] or box_polygon(det["box"])
    keep = np.ones(depth.shape, bool)
    if plane is not None:
        rows, cols = np.nonzero(np.isfinite(depth) & (depth > 0.3))
        keep[rows, cols] = D.floor_height(depth, camera, plane, rows, cols) > D.FLOOR_BAND
    distance = D._outline_range(depth, polygon, keep)
    if not distance:
        return np.zeros((0, 3)), np.zeros(0), None, "no range"
    mask = D._mask(depth.shape, polygon) & np.isfinite(depth) & (depth > 0.3) & keep
    rows, cols = np.nonzero(mask)
    z = depth[rows, cols]
    near = np.abs(z - distance) <= KINDS[kind].extent
    rows, cols, z = rows[near], cols[near], z[near]
    order = np.lexsort((z, cols))
    rows, cols, z = rows[order], cols[order], z[order]
    starts = np.unique(cols, return_index=True)[1]
    front = np.repeat(z[starts], np.diff(np.append(starts, len(z))))
    near = z <= front + D.COLUMN_BAND
    rows, cols = rows[near], cols[near]
    x, y, zz = D._camera_points(depth, camera, rows, cols)
    return np.stack([x, y, zz], axis=1), np.ones(len(zz)), distance, ""


def _box_pixels(depth, box, core=1.0):
    h, w = depth.shape
    x0, y0, x1, y1 = box[0] * w / 1000, box[1] * h / 1000, box[2] * w / 1000, box[3] * h / 1000
    mx, my = (x1 - x0) * (1 - core) / 2, (y1 - y0) * (1 - core) / 2
    r0, r1, c0, c1 = int(y0 + my), int(math.ceil(y1 - my)), int(x0 + mx), int(math.ceil(x1 - mx))
    rows, cols = np.mgrid[r0:r1, c0:c1]
    rows, cols = rows.ravel(), cols.ravel()
    z = depth[rows, cols]
    ok = np.isfinite(z) & (z > 0.2) & (z < 15.0)
    return rows[ok], cols[ok], z[ok]


def method_percentile35(depth, det, camera, plane, kind="ladder"):
    """The teammate's localizer_core.foreground_depth: box pixels at or under the 35th percentile."""
    from ultron.pipeline import depth_points as D

    rows, cols, z = _box_pixels(depth, det["box"])
    if len(z) < 10:
        return np.zeros((0, 3)), np.zeros(0), None, "no depth"
    keep = z <= np.percentile(z, 35)
    x, y, zz = D._camera_points(depth, camera, rows[keep], cols[keep])
    return np.stack([x, y, zz], axis=1), np.ones(len(zz)), float(np.median(zz)), ""


def method_core25(depth, det, camera, plane, kind="ladder"):
    """protocol/lidar.py's rule on depth (lift's box-only fallback): middle 60 % of the box, 25th percentile."""
    from ultron.pipeline import depth_points as D

    rows, cols, z = _box_pixels(depth, det["box"], core=0.6)
    if len(z) < 5:
        return np.zeros((0, 3)), np.zeros(0), None, "no depth"
    cut = np.percentile(z, 25)
    keep = z <= cut
    x, y, zz = D._camera_points(depth, camera, rows[keep], cols[keep])
    return np.stack([x, y, zz], axis=1), np.ones(len(zz)), float(cut), ""


METHODS = {
    "object_points": method_object_points,
    "object_points_box": method_object_points_box,
    "legacy_lift": method_legacy,
    "percentile35_box": method_percentile35,
    "core25_box": method_core25,
}
NEAR = 0.10  # metres: a point this close to the ladder's lidar points is on the ladder


LIDAR_TOP, LIDAR_BOTTOM = 14.5, -52.0  # degrees: the RoboSense's vertical field of view


def in_lidar_view(points_cam, T_cam_lidar):
    """Camera-frame points the lidar can see at all (its vertical field of view)."""
    T = np.linalg.inv(T_cam_lidar)
    p = np.asarray(points_cam, float) @ T[:3, :3].T + T[:3, 3]
    elevation = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
    return (elevation < LIDAR_TOP) & (elevation > LIDAR_BOTTOM)


def classify(points, ladder, other, T_cam_lidar=None):
    """Per point: 0 on the ladder (within NEAR of its lidar points), 1 on other structure, 2 near
    nothing, 3 out of the lidar's view (cannot be checked)."""
    on_ladder = VoxelSet(ladder).near(points, NEAR) if len(ladder) else np.zeros(len(points), bool)
    on_other = VoxelSet(other).near(points, NEAR) if len(other) else np.zeros(len(points), bool)
    cls = np.where(on_ladder, 0, np.where(on_other, 1, 2))
    if T_cam_lidar is not None:
        cls[(cls == 2) & ~in_lidar_view(points, T_cam_lidar)] = 3
    return cls


RAY_CELL = 4  # colour pixels (0.36 degrees): lidar points in the same cell are on the same ray
NULL_OFFSET = (
    0.04  # metres: what the lidar's own points read with this metric (the cell's minimum of several scans)
)


def ray_errors(points, ladder, camera):
    """Per depth point, its range minus the nearest range of the ladder's lidar points along about
    the same ray (in the same RAY_CELL pixel cell); NaN where no lidar point is. Larger cells or
    taking in neighbouring cells reads the depth too long by up to 6 cm at 1-3 m (an inclined rail
    is nearer a little further up)."""

    def cells(p):
        u = camera.fx * p[:, 0] / p[:, 2] + camera.cx
        v = camera.fy * p[:, 1] / p[:, 2] + camera.cy
        return np.floor(u / RAY_CELL).astype(int), np.floor(v / RAY_CELL).astype(int)

    if len(ladder) == 0 or len(points) == 0:
        return np.full(len(points), np.nan)
    w, h = camera.width // RAY_CELL + 3, camera.height // RAY_CELL + 3
    grid = np.full((h, w), np.inf)
    lu, lv = cells(ladder)
    ok = (lu >= 0) & (lu < w - 2) & (lv >= 0) & (lv < h - 2)
    np.minimum.at(grid, (lv[ok] + 1, lu[ok] + 1), ladder[ok, 2])
    near = grid
    pu, pv = cells(points)
    out = np.full(len(points), np.nan)
    ok = (pu >= 0) & (pu < w - 2) & (pv >= 0) & (pv < h - 2)
    z = near[pv[ok] + 1, pu[ok] + 1]
    out[np.nonzero(ok)[0]] = np.where(np.isfinite(z), points[ok, 2] - z, np.nan)
    return out


def command_eval(args):
    import time as _time

    from ultron.pipeline import depth_points
    from ultron.pipeline.depth_points import floor_plane

    bias = depth_points.RANGE_BIAS if args.bias is None else args.bias
    rows_out = []
    for bag in args.bags:
        folder = Path(args.out) / "cache" / bag
        labels = json.loads((folder / "labels.json").read_text())
        meta = json.loads((folder / "frames.json").read_text())
        camera = Calibration(meta["intrinsics"], meta["image_size"])
        camera.range_bias = bias
        frames = {f["key"]: f for f in meta["frames"]}
        T_cam_lidar = load_extrinsic(folder)
        by_key = {}
        for label in labels:
            by_key.setdefault(label["key"], []).append(label)
        for key, items in sorted(by_key.items()):
            depth = np.load(folder / f"{key}.npz")["depth"]
            ref = np.load(folder / f"{key}.ref.npz")
            plane = floor_plane(depth, camera)
            for label in items:
                det = frames[key]["detections"][label["index"]]
                ladder, other = ref[f"ladder_{label['index']}"], ref["other"]
                visible = ref[f"visible_{label['index']}"]
                for name in args.methods:
                    start = _time.perf_counter()
                    points, weights, rng, reason = METHODS[name](depth, det, camera, plane)
                    elapsed = _time.perf_counter() - start
                    row = dict(
                        label,
                        method=name,
                        ms=round(1000 * elapsed, 2),
                        n=int(len(points)),
                        range=None if rng is None else round(float(rng), 4),
                        reason=reason,
                    )
                    if rng is not None and label["lidar_range"] is not None:
                        row["error"] = round(float(rng) - label["lidar_range"], 4)
                    if len(points) and label["lidar_range"] is not None:
                        seen = in_lidar_view(points, T_cam_lidar)
                        if seen.sum() >= 5:  # like for like: the depth points the lidar could see
                            row["error_seen"] = round(
                                float(np.median(points[seen, 2])) - label["lidar_range"], 4
                            )
                    if len(points) and len(ladder):
                        # The metric's own offset: the lidar's current points measured the same way.
                        null = (
                            ray_errors(np.asarray(visible, float), ladder, camera)
                            if len(visible)
                            else np.zeros(0)
                        )
                        null = null[np.isfinite(null)]
                        offset = float(np.median(null)) if len(null) >= 5 else NULL_OFFSET
                        along = ray_errors(np.asarray(points, float), ladder, camera)
                        along = along[np.isfinite(along)] - offset
                        if len(along) >= 5:
                            row["ray_error"] = round(float(np.median(along)), 4)
                            row["ray_within_10cm"] = round(float((np.abs(along) < 0.1).mean()), 4)
                            row["ray_null_offset"] = round(offset, 4)
                        cls = classify(points, ladder, other, T_cam_lidar)
                        w = np.asarray(weights, float)
                        checked = cls != 3
                        if checked.sum():
                            row.update(
                                on_ladder=round(float((cls[checked] == 0).mean()), 4),
                                on_other=round(float((cls[checked] == 1).mean()), 4),
                                on_nothing=round(float((cls[checked] == 2).mean()), 4),
                                on_ladder_weighted=round(
                                    float(w[cls == 0].sum() / max(w[checked].sum(), 1e-9)), 4
                                ),
                                unchecked=round(float((~checked).mean()), 4),
                            )
                        if len(visible):
                            row["completeness"] = round(float(VoxelSet(points).near(visible, NEAR).mean()), 4)
                    rows_out.append(row)
            print(bag, key, len(items), flush=True)
    out = Path(args.out) / args.results
    out.write_text(json.dumps(rows_out, indent=0))
    print(len(rows_out), "rows ->", out)


# ---------------------------------------------------------------- pictures

CLASS_COLOURS = (
    (60, 220, 60),
    (0, 160, 255),
    (0, 0, 255),
    (160, 160, 160),
)  # ladder green, other orange, nothing red, out of lidar view grey


def draw_case(folder, key, label, method, camera, title=""):
    """Colour frame with the outline, the ladder's lidar points (cyan rings) and the method's depth
    points by class; beside it the depth image with the outline."""
    import cv2

    from ultron.pipeline.depth_points import floor_plane

    meta_det = json.loads((folder / "frames.json").read_text())
    det = {f["key"]: f for f in meta_det["frames"]}[key]["detections"][label["index"]]
    image = cv2.imread(str(folder / f"{key}.jpg"))
    depth = np.load(folder / f"{key}.npz")["depth"]
    ref = np.load(folder / f"{key}.ref.npz")
    ladder, other = ref[f"ladder_{label['index']}"], ref["other"]
    points, weights, rng, reason = METHODS[method](depth, det, camera, floor_plane(depth, camera))

    def pix(p):
        p = p[p[:, 2] > 0.3]
        return np.stack(
            [camera.fx * p[:, 0] / p[:, 2] + camera.cx, camera.fy * p[:, 1] / p[:, 2] + camera.cy], 1
        ).astype(int)

    for u, v in pix(ladder):
        cv2.circle(image, (u, v), 3, (255, 255, 0), 1)
    if len(points):
        cls = classify(points, ladder, other, load_extrinsic(folder))
        for (u, v), c in zip(pix(points), cls):
            cv2.circle(image, (u, v), 1, CLASS_COLOURS[c], -1)
    polygon = np.array(
        [
            [x * camera.width / 1000, y * camera.height / 1000]
            for x, y in (det["outline"] or box_polygon(det["box"]))
        ],
        np.int32,
    )
    cv2.polylines(image, [polygon], True, (255, 255, 255), 2)
    view = cv2.applyColorMap(np.clip(depth / 8 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    view[~(depth > 0)] = 0
    view = cv2.resize(view, (camera.width, camera.height), interpolation=cv2.INTER_NEAREST)
    cv2.polylines(view, [polygon], True, (255, 255, 255), 2)
    text = (
        f"{folder.name[:12]} {key} {label['ladder']} lidar {label['lidar_range']} m | {method}: "
        f"{'-' if rng is None else round(rng, 2)} m {reason} {title}"
    )
    tile = np.hstack([image, view])
    cv2.rectangle(tile, (0, 0), (tile.shape[1], 44), (0, 0, 0), -1)
    cv2.putText(tile, text, (10, 32), 0, 1.0, (255, 255, 255), 2)
    return cv2.resize(tile, (1280, 360))


def command_pictures(args):
    """Contact sheets: every labelled detection's lidar reference (labels_<bag>_<n>.jpg), and the
    worst cases of each method by range error and by wrong points (worst_<method>.jpg)."""
    import cv2

    out = Path(args.out)
    results = json.loads((out / "results.json").read_text()) if (out / "results.json").is_file() else []
    for bag in args.bags:
        folder = out / "cache" / bag
        camera = Calibration(
            *[json.loads((folder / "frames.json").read_text())[k] for k in ("intrinsics", "image_size")]
        )
        camera.range_bias = RANGE_BIAS_MEASURED
        labels = json.loads((folder / "labels.json").read_text())
        if args.labels:
            for n in range(0, len(labels), 12):
                tiles = [
                    draw_case(folder, l["key"], l, "object_points", camera)
                    for l in labels[n : n + 12 : args.every]
                ]
                if tiles:
                    cv2.imwrite(
                        str(out / f"labels_{bag[:12]}_{n // 12:02}.jpg"),
                        np.vstack(tiles),
                        [cv2.IMWRITE_JPEG_QUALITY, 80],
                    )
        for method in args.methods:
            rows = [r for r in results if r["bag"] == bag and r["method"] == method]
            by_error = sorted((r for r in rows if "error" in r), key=lambda r: -abs(r["error"]))[: args.worst]
            by_points = sorted((r for r in rows if "on_ladder" in r), key=lambda r: r["on_ladder"])[
                : args.worst
            ]
            tiles = [
                draw_case(folder, r["key"], r, method, camera, f"err {r['error']:+.2f}") for r in by_error
            ]
            tiles += [
                draw_case(folder, r["key"], r, method, camera, f"on ladder {r['on_ladder']:.0%}")
                for r in by_points
            ]
            if tiles:
                cv2.imwrite(
                    str(out / f"worst_{bag[:12]}_{method}.jpg"),
                    np.vstack(tiles),
                    [cv2.IMWRITE_JPEG_QUALITY, 80],
                )


# ---------------------------------------------------------------- camera mount: config and two-pass check

MOUNT_FILE = ROOT / "config" / "robot" / "camera_mount.json"
RANGE_BIAS_MEASURED = 0.0013  # 1/m^2: fitted on hall ladders, see depth_points.RANGE_BIAS
# real.yaml (ros2_ws/src/ultron_b2_description/calibration, all TO_VERIFY): lidar_link at base
# (0.342, 0, 0.10), cam_head_link at (0.45, 0, 0.13) pitched up 0.2219 rad (from the MuJoCo scene).
NOMINAL_CAMERA_FROM_LIDAR = (0.108, 0.0, 0.03, -0.2219)


def rotation_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def nominal_mount(lidar_height):
    """T_base_cam of real.yaml's nominal mount, in this file's base frame (floor under the lidar)."""
    dx, dy, dz, pitch = NOMINAL_CAMERA_FROM_LIDAR
    T = np.eye(4)
    T[:3, :3] = rotation_y(pitch) @ R_NOMINAL.T  # optical -> body, then pitched (negative = nose up)
    T[:3, 3] = [dx, dy, lidar_height + dz]
    return T


def write_mount(folder, alternative):
    fit = json.loads((folder / "extrinsic.json").read_text())
    other = json.loads((folder / alternative).read_text())
    T = np.asarray(fit["T_base_cam"])
    moved = np.asarray(fit["camera_in_lidar_m"]) - np.asarray(other["camera_in_lidar_m"])
    config = {
        "schema": "ultron.camera_mount/v1",
        "T_base_cam": T.round(5).tolist(),
        "frames": "T_base_cam maps points in the D455 colour optical frame (x right, y down, z forward) to the "
        "robot base: level (gravity up from the floor plane), origin on the floor straight below "
        "lidar_link, x along lidar_link's x. The online pipeline's robot pose (x, y, yaw) is the lidar's, "
        "so a camera point lands in the map at pose (+) T_base_cam p.",
        "T_lidar_cam": fit["T_lidar_cam"],
        "T_base_lidar": fit["T_base_lidar"],
        "camera_height_m": fit["camera_height_m"],
        "lidar_height_m": fit["lidar_height_m"],
        "camera_in_lidar_m": fit["camera_in_lidar_m"],
        "depth_range_bias": RANGE_BIAS_MEASURED,
        "depth_range_bias_note": "points of thin kinds (ladders) are pulled in by depth_range_bias * z^3 (z in m): on "
        "ladders the D455 read long against the lidar by about -4 / +5 / +13 / +26 cm at "
        "1-3 / 3-4 / 4-5 / 5-6 m (scripts/depth_eval.py, docs/DEPTH_POINTS.md)",
        "camera_rpy_deg": dict(zip(("roll", "pitch", "yaw"), fit["camera_rpy_deg_of_body"])),
        "uncertainty": {
            "bootstrap_sd_translation_m": fit["bootstrap_sd_translation_m"],
            "bootstrap_sd_rotation_deg": fit["bootstrap_sd_rotation_deg"],
            "forward_offset_vs_depth_gate_m": round(float(moved[0]), 4),
            "note": "translation trades against the D455's range bias (it reads 1-2 % long past 3 m): fitted on "
            "depth up to 3 m; up to 5 m moves the camera by the vector above. Expect +-2 cm forward.",
            "lidar_floor_tilt_sd_deg": fit["lidar_floor_tilt_sd_deg"],
            "lidar_height_sd_m": fit["lidar_height_sd_m"],
            "camera_floor_height_m": fit["camera_floor_height_m"],
            "camera_floor_vs_mount_tilt_deg": fit["camera_floor_vs_mount_tilt_deg"],
        },
        "nominal_real_yaml": {
            "camera_from_lidar_m": list(NOMINAL_CAMERA_FROM_LIDAR[:3]),
            "pitch_deg": round(math.degrees(NOMINAL_CAMERA_FROM_LIDAR[3]), 2),
            "note": "ros2_ws/src/ultron_b2_description/calibration/real.yaml, TO_VERIFY values taken from the "
            "MuJoCo scene; the measured camera sits about 9 cm further back and is level, not "
            "pitched up 12.7 degrees",
        },
        "provenance": f"scripts/depth_eval.py extrinsic on {Path(fit['bag']).name} ({fit['frames']} frames, robot turning "
        f"< {MAX_TURN_RATE} rad/s, depth 0.8-{fit['max_depth']} m, ladders masked out): point-to-plane ICP of "
        "deskewed /scan_cloud sweeps onto the registered depth of whole frames (walls, floor); lidar "
        "floor plane per sweep for T_base_lidar. No targets; measured on the 2026-11-28 hall recording.",
    }
    MOUNT_FILE.write_text(json.dumps(config, indent=1) + "\n")
    return config


def nearest(a, b, chunk=2000):
    """Distance from each point of `a` to its nearest point of `b` (brute force, chunked)."""
    a, b = np.asarray(a, np.float32), np.asarray(b, np.float32)
    out = np.empty(len(a), np.float32)
    for k in range(0, len(a), chunk):
        d = ((a[k : k + chunk, None, :] - b[None, :, :]) ** 2).sum(-1)
        out[k : k + chunk] = np.sqrt(d.min(axis=1))
    return out


def command_mount(args):
    """Write config/robot/camera_mount.json from the hall fit, then check it on hall_A, seen on
    both passes: its depth points placed in the map four ways (6-DoF odometry pose + fitted
    T_lidar_cam; level (x, y, yaw) pose + measured mount; level pose + real.yaml's nominal mount;
    level pose with the camera level at the pose, as lift.py assumed) and compared with the ladder's
    lidar points: per frame, and pass 2's depth points against pass 1's lidar points (and back)."""
    from ultron.pipeline.depth_points import camera_to_base, floor_plane, object_points

    rng = np.random.default_rng(0)
    folder = Path(args.out) / "cache" / args.bag
    config = write_mount(folder, args.alternative)
    T_base_cam = np.asarray(config["T_base_cam"])
    T_lidar_cam = np.asarray(config["T_lidar_cam"])
    mounts = {
        "6dof_pose_fitted": None,
        "level_pose_measured_mount": T_base_cam,
        "level_pose_nominal_mount": nominal_mount(config["lidar_height_m"]),
        "level_pose_no_mount": "legacy",
    }
    meta = json.loads((folder / "frames.json").read_text())
    camera = Calibration(meta["intrinsics"], meta["image_size"])
    camera.range_bias = config["depth_range_bias"]
    frames = {f["key"]: f for f in meta["frames"]}
    labels = [l for l in json.loads((folder / "labels.json").read_text()) if l["ladder"] == args.ladder]
    t0 = meta["frames"][0]["stamp"]
    depth_pts = {name: {"pass1": [], "pass2": []} for name in mounts}
    lidar_pts = {"pass1": [], "pass2": []}
    frame_nn = {name: [] for name in mounts}
    for label in labels:
        depth = np.load(folder / f"{label['key']}.npz")["depth"]
        ref = np.load(folder / f"{label['key']}.ref.npz")
        T_world_cam = ref["T_world_cam"]  # levelled odometry frame, 6-DoF
        T_world_lidar = T_world_cam @ np.linalg.inv(T_lidar_cam)
        yaw = math.atan2(T_world_lidar[1, 0], T_world_lidar[0, 0])
        det = frames[label["key"]]["detections"][label["index"]]
        found = object_points(
            depth, det["outline"] or det["box"], camera, "ladder", floor=floor_plane(depth, camera)
        )
        model = ref[f"ladder_{label['index']}"]
        if len(found) < 20 or len(model) < 20:
            continue
        which = "pass1" if label["stamp"] - t0 < args.split else "pass2"
        lidar = model @ T_world_cam[:3, :3].T + T_world_cam[:3, 3]
        lidar_pts[which].append(lidar[rng.choice(len(lidar), min(len(lidar), 400), replace=False)])
        seen = in_lidar_view(found.points, np.linalg.inv(T_lidar_cam))
        pick = rng.choice(len(found), min(len(found), 600), replace=False)
        for name, mount in mounts.items():
            points = found.points[pick]
            if mount is None:
                world = points @ T_world_cam[:3, :3].T + T_world_cam[:3, 3]
            else:
                base = camera_to_base(points, None if isinstance(mount, str) else mount)
                if isinstance(mount, str):
                    base[:, 2] += config["camera_height_m"]
                c, s_ = math.cos(yaw), math.sin(yaw)
                world = np.stack(
                    [
                        T_world_lidar[0, 3] + c * base[:, 0] - s_ * base[:, 1],
                        T_world_lidar[1, 3] + s_ * base[:, 0] + c * base[:, 1],
                        T_world_lidar[2, 3] - config["lidar_height_m"] + base[:, 2],
                    ],
                    axis=1,
                )
            depth_pts[name][which].append(world)
            if seen[pick].sum() >= 20:
                frame_nn[name].append(nearest(world[seen[pick]], lidar))
    report = {
        "ladder": args.ladder,
        "frames": {k: len(v) for k, v in lidar_pts.items()},
        "note": "distances from depth points (in the lidar's view) to the nearest lidar point of the ladder",
    }
    union = {k: np.concatenate(v) for k, v in lidar_pts.items() if v}
    if len(union) == 2:
        report["lidar_pass2_to_pass1_median_m"] = round(
            float(np.median(nearest(union["pass2"], union["pass1"]))), 3
        )
    for name in mounts:
        nn = np.concatenate(frame_nn[name]) if frame_nn[name] else np.zeros(0)
        entry = {
            "same_frame_median_m": round(float(np.median(nn)), 3) if len(nn) else None,
            "same_frame_within_10cm": round(float((nn < 0.1).mean()), 3) if len(nn) else None,
        }
        if len(union) == 2 and depth_pts[name]["pass1"] and depth_pts[name]["pass2"]:
            d2 = np.concatenate(depth_pts[name]["pass2"])
            d1 = np.concatenate(depth_pts[name]["pass1"])
            d2 = d2[in_lidar_band(d2, union)]
            d1 = d1[in_lidar_band(d1, union)]
            for tag, d, other in (
                ("pass2_depth_to_pass1_lidar", d2, union["pass1"]),
                ("pass1_depth_to_pass2_lidar", d1, union["pass2"]),
                (
                    "pass2_depth_to_pass1_depth",
                    d2,
                    d1[rng.choice(len(d1), min(len(d1), 8000), replace=False)],
                ),
            ):
                nn2 = nearest(d[rng.choice(len(d), min(len(d), 4000), replace=False)], other)
                entry[tag + "_median_m"] = round(float(np.median(nn2)), 3)
                entry[tag + "_within_10cm"] = round(float((nn2 < 0.1).mean()), 3)
            # Nearest-neighbour distances to a dense cloud forgive shifts: report what a known
            # 10 cm shift reads, and the xy shift that best lines pass 2 up with pass 1.
            a = d2[rng.choice(len(d2), min(len(d2), 600), replace=False)]
            b = d1[rng.choice(len(d1), min(len(d1), 4000), replace=False)]
            entry["pass2_shifted_10cm_x_median_m"] = round(float(np.median(nearest(a + [0.1, 0, 0], b))), 3)
            entry["pass2_shifted_10cm_y_median_m"] = round(float(np.median(nearest(a + [0, 0.1, 0], b))), 3)
            entry["pass2_to_pass1_fitted_shift_xy_m"] = best_shift(a, b)
        report[name] = entry
    if len(union) == 2:
        a = union["pass2"][rng.choice(len(union["pass2"]), min(len(union["pass2"]), 600), replace=False)]
        b = union["pass1"][rng.choice(len(union["pass1"]), min(len(union["pass1"]), 4000), replace=False)]
        report["lidar_pass2_to_pass1_fitted_shift_xy_m"] = best_shift(a, b)
    (Path(args.out) / "mount_check.json").write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))


def best_shift(a, b, reach=0.3, step=0.02):
    """The xy shift of `a` (coarse to fine grid) that minimises its median distance to `b`: [dx, dy, |d|]."""
    best = np.zeros(2)
    for size in (step * 4, step, step / 4):
        grid = (
            np.arange(-reach, reach + 1e-9, size)
            if size == step * 4
            else np.arange(-2 * size * 4, 2 * size * 4 + 1e-9, size)
        )
        centre = best.copy()
        scores = [
            (
                float(np.median(nearest(a + [centre[0] + dx, centre[1] + dy, 0], b))),
                centre[0] + dx,
                centre[1] + dy,
            )
            for dx in grid
            for dy in grid
        ]
        _, bx, by = min(scores)
        best = np.array([bx, by])
    return [round(float(best[0]), 3), round(float(best[1]), 3), round(float(np.linalg.norm(best)), 3)]


def in_lidar_band(points, union):
    """Points within the height band the lidar covered on the ladder (its field of view)."""
    z = np.concatenate(list(union.values()))[:, 2]
    return (points[:, 2] >= np.percentile(z, 1)) & (points[:, 2] <= np.percentile(z, 99))


# ---------------------------------------------------------------- summary

BINS = ((1, 2), (2, 3), (3, 4), (4, 5), (5, 6), (6, 8))


def _stats(rows):
    def med(values, f=np.median):
        values = [v for v in values if v is not None]
        return f(values) if values else float("nan")

    errors = [r["error"] for r in rows if "error" in r]
    seen = [r["error_seen"] for r in rows if "error_seen" in r]
    checked = [r for r in rows if "on_ladder" in r]
    return dict(
        n=len(rows),
        ranged=len(errors),
        abs_err=med(np.abs(errors)) if errors else float("nan"),
        p90_err=float(np.percentile(np.abs(errors), 90)) if errors else float("nan"),
        bias=med(errors),
        seen_abs=med(np.abs(seen)) if seen else float("nan"),
        seen_bias=med(seen),
        on_ladder=med([r["on_ladder"] for r in checked], np.mean),
        on_other=med([r["on_other"] for r in checked], np.mean),
        on_nothing=med([r["on_nothing"] for r in checked], np.mean),
        weighted=med([r["on_ladder_weighted"] for r in checked], np.mean),
        complete=med([r.get("completeness") for r in checked], np.mean),
        points=med([r["n"] for r in rows]),
        ray_abs=med([abs(r["ray_error"]) for r in rows if "ray_error" in r]),
        ray_bias=med([r["ray_error"] for r in rows if "ray_error" in r]),
        ray_10=med([r["ray_within_10cm"] for r in rows if "ray_error" in r], np.mean),
        ms=med([r["ms"] for r in rows]),
        empty=sum(r["n"] == 0 for r in rows),
    )


def table(groups, title):
    lines = [
        f"**{title}**",
        "",
        "| group | n | range err median abs / p90 / bias (m) | along-ray err abs / bias (m) | along-ray within 10 cm | on ladder | other | nothing | on ladder, weighted | lidar points covered | points | empty | ms |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for name, rows in groups:
        if not rows:
            continue
        s = _stats(rows)
        lines.append(
            f"| {name} | {s['n']} | {s['abs_err']:.2f} / {s['p90_err']:.2f} / {s['bias']:+.2f} | "
            f"{s['ray_abs']:.3f} / {s['ray_bias']:+.3f} | {s['ray_10']:.1%} | {s['on_ladder']:.1%} | {s['on_other']:.1%} | "
            f"{s['on_nothing']:.1%} | {s['weighted']:.1%} | {s['complete']:.1%} | {s['points']:.0f} | {s['empty']} | {s['ms']:.1f} |"
        )
    return "\n".join(lines) + "\n"


def command_summary(args):
    results = json.loads((Path(args.out) / args.results).read_text())
    methods = list(dict.fromkeys(r["method"] for r in results))
    text = [
        table(
            [(m, [r for r in results if r["method"] == m]) for m in methods],
            "All labelled detections, by method",
        )
    ]
    for m in args.detail:
        rows = [r for r in results if r["method"] == m]
        text.append(
            table(
                [
                    (f"{lo}-{hi} m", [r for r in rows if r["lidar_range"] and lo <= r["lidar_range"] < hi])
                    for lo, hi in BINS
                ],
                f"{m} by lidar range",
            )
        )
        text.append(
            table(
                [
                    (ladder, [r for r in rows if r["ladder"] == ladder])
                    for ladder in sorted({r["ladder"] for r in rows})
                ],
                f"{m} by ladder",
            )
        )
    out = "\n".join(text)
    (Path(args.out) / (Path(args.results).stem + "_summary.md")).write_text(out)
    print(out)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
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
    label = sub.add_parser("label")
    label.add_argument("bags", nargs="+")
    evaluate = sub.add_parser("eval")
    evaluate.add_argument("bags", nargs="+", help="bag folder names under cache/")
    evaluate.add_argument("--methods", nargs="+", default=list(METHODS))
    evaluate.add_argument("--bias", type=float, help="depth_points.RANGE_BIAS for this run")
    evaluate.add_argument("--results", default="results.json")
    pictures = sub.add_parser("pictures")
    pictures.add_argument("bags", nargs="+", help="bag folder names under cache/")
    pictures.add_argument("--methods", nargs="*", default=["object_points", "legacy_lift"])
    pictures.add_argument("--labels", action="store_true", help="also draw every labelled detection")
    pictures.add_argument("--every", type=int, default=1)
    pictures.add_argument("--worst", type=int, default=4)
    mount = sub.add_parser("mount")
    mount.add_argument("--bag", default="rosbag2_2026_11_28-00_48_42")
    mount.add_argument("--alternative", default="extrinsic_d5.json")
    mount.add_argument("--ladder", default="hall_A")
    mount.add_argument(
        "--split", type=float, default=20.0, help="seconds from the start: pass 1 before, pass 2 after"
    )
    summary = sub.add_parser("summary")
    summary.add_argument("--results", default="results.json")
    summary.add_argument("--detail", nargs="*", default=["object_points", "legacy_lift"])
    args = parser.parse_args()
    {
        "summary": command_summary,
        "mount": command_mount,
        "pictures": command_pictures,
        "scan": command_scan,
        "lidar": command_lidar,
        "extrinsic": command_extrinsic,
        "label": command_label,
        "eval": command_eval,
    }[args.command](args)


if __name__ == "__main__":
    main()
