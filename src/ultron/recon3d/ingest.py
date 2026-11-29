"""Ingest a decompressed rosbag2 sqlite3 bag into slim, offline-friendly files.

Writes npz clouds (xyz,intensity,ring,t), imu.npz, camera jpg/png16 + index.
Pure rosbags + numpy/cv2; no ROS install needed.
"""
import json, sys, time
from pathlib import Path
import numpy as np
import cv2
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

TOP = {
    "cloud": "/scan_cloud",
    "imu": "/imu/data",
    "rgb": "/camera_depth/head/color/image_raw",
    "depth": "/camera_depth/head/depth/image_rect_raw",
    "rgb_info": "/camera_depth/head/color/camera_info",
    "depth_info": "/camera_depth/head/depth/camera_info",
    "tf_static": "/tf_static",
}

def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9

def cloud_to_arr(m):
    n = m.width * m.height
    dt = np.dtype({"names": [f.name for f in m.fields],
                   "formats": [{7: "<f4", 8: "<f8", 4: "<u2", 2: "u1", 6: "<u4"}[f.datatype] for f in m.fields],
                   "offsets": [f.offset for f in m.fields], "itemsize": m.point_step})
    a = np.frombuffer(bytes(m.data), dtype=dt, count=n)
    ok = np.isfinite(a["x"]) & np.isfinite(a["y"]) & np.isfinite(a["z"])
    a = a[ok]
    xyz = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float32)
    return xyz, a["intensity"].astype(np.float32), a["ring"].astype(np.uint8), a["timestamp"].astype(np.float64)

def ingest(bag_dir, out, max_rgb_fps=0.0):
    out = Path(out); (out / "clouds").mkdir(parents=True, exist_ok=True)
    (out / "rgb").mkdir(exist_ok=True); (out / "depth").mkdir(exist_ok=True)
    imu, cl_idx, rgb_idx, dep_idx, infos, tf = [], [], [], [], {}, []
    counts = {k: 0 for k in TOP}
    last_rgb = -1.0
    ts = get_typestore(Stores.ROS2_HUMBLE)
    with AnyReader([Path(bag_dir)], default_typestore=ts) as r:
        conns = [c for c in r.connections if c.topic in TOP.values()]
        for c, t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            tp = c.topic
            if tp == TOP["cloud"]:
                xyz, it, ring, pt = cloud_to_arr(m)
                h = stamp(m.header)
                np.savez(out / "clouds" / f"{len(cl_idx):06d}.npz", xyz=xyz, i=it, ring=ring, t=pt)
                cl_idx.append((h, t * 1e-9)); counts["cloud"] += 1
            elif tp == TOP["imu"]:
                a, g, q = m.linear_acceleration, m.angular_velocity, m.orientation
                imu.append((stamp(m.header), t * 1e-9, a.x, a.y, a.z, g.x, g.y, g.z, q.x, q.y, q.z, q.w)); counts["imu"] += 1
            elif tp == TOP["rgb"]:
                h = stamp(m.header)
                if max_rgb_fps and h - last_rgb < 1.0 / max_rgb_fps: continue
                last_rgb = h
                img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
                fn = f"rgb/{int(h*1e9)}.jpg"
                cv2.imwrite(str(out / fn), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
                rgb_idx.append((h, t * 1e-9, fn)); counts["rgb"] += 1
            elif tp == TOP["depth"]:
                h = stamp(m.header)
                img = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width)
                fn = f"depth/{int(h*1e9)}.png"
                cv2.imwrite(str(out / fn), img)
                dep_idx.append((h, t * 1e-9, fn)); counts["depth"] += 1
            elif tp in (TOP["rgb_info"], TOP["depth_info"]):
                key = "rgb" if tp == TOP["rgb_info"] else "depth"
                if key not in infos:
                    infos[key] = dict(frame=m.header.frame_id, w=m.width, h=m.height, K=list(m.k), D=list(m.d))
            elif tp == TOP["tf_static"]:
                for x in m.transforms:
                    tr, q = x.transform.translation, x.transform.rotation
                    tf.append(dict(parent=x.header.frame_id, child=x.child_frame_id, t=[tr.x, tr.y, tr.z], q=[q.x, q.y, q.z, q.w]))
    np.save(out / "imu.npy", np.array(imu))
    np.save(out / "clouds_index.npy", np.array(cl_idx))
    json.dump(dict(rgb=rgb_idx, depth=dep_idx), open(out / "frames_index.json", "w"))
    json.dump(dict(counts=counts, infos=infos, tf_static=tf), open(out / "ingest.json", "w"), indent=1)
    return counts

if __name__ == "__main__":
    t = time.time(); c = ingest(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 0.0)
    print(c, "%.0fs" % (time.time() - t))
