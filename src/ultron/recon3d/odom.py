"""Lidar odometry (KISS-ICP, deskewed with per-point time) from ingested clouds."""
import sys, json
from pathlib import Path
import numpy as np
from kiss_icp.config import KISSConfig
from kiss_icp.pipeline import KissICP

def run(ing, min_range=0.4, max_range=15.0, voxel=0.1, deskew=True, t_off=0.0):
    cfg = KISSConfig()
    cfg.data.min_range, cfg.data.max_range, cfg.data.deskew = min_range, max_range, deskew
    cfg.mapping.voxel_size = voxel
    k = KissICP(cfg)
    idx = np.load(Path(ing) / "clouds_index.npy")
    poses, stamps = [], []
    for i, (h, _) in enumerate(idx):
        d = np.load(Path(ing) / "clouds" / f"{i:06d}.npz")
        t = d["t"]; span = max(t.max() - t.min(), 1e-6)
        k.register_frame(d["xyz"].astype(np.float64), (t - t.min()) / span)
        poses.append(k.last_pose.copy()); stamps.append(h)
    return np.array(stamps), np.array(poses)

def save_tum(path, stamps, poses):
    from scipy.spatial.transform import Rotation as R
    q = R.from_matrix(poses[:, :3, :3]).as_quat()
    np.savetxt(path, np.c_[stamps, poses[:, :3, 3], q], fmt="%.9f")

if __name__ == "__main__":
    ing, out = sys.argv[1], sys.argv[2]
    s, p = run(ing); np.save(Path(out) / "poses_kiss.npy", p); np.save(Path(out) / "stamps.npy", s)
    save_tum(Path(out) / "traj_kiss.tum", s, p)
    d = np.linalg.norm(np.diff(p[:, :3, 3], axis=0), axis=1).sum()
    print("scans", len(s), "path %.1f m" % d, "start-end %.2f m" % np.linalg.norm(p[-1, :3, 3] - p[0, :3, 3]))
