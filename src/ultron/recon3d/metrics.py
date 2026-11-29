"""Map quality: RANSAC plane residual sigma (wall sharpness) and trajectory stats."""
import sys, json
from pathlib import Path
import numpy as np, open3d as o3d

def plane_sigma(pc, n_planes=6, thr=0.05, sample=1_500_000):
    if len(pc.points) > sample: pc = pc.random_down_sample(sample / len(pc.points))
    out, rest = [], pc
    for _ in range(n_planes):
        if len(rest.points) < 5000: break
        m, inl = rest.segment_plane(thr, 3, 2000)
        pts = np.asarray(rest.select_by_index(inl).points)
        d = pts @ np.array(m[:3]) + m[3]
        keep = np.abs(d) < thr
        if keep.sum() < 5000: break
        out.append(dict(normal=[round(x, 3) for x in m[:3]], n=int(keep.sum()), sigma_cm=round(float(d[keep].std() * 100), 2)))
        rest = rest.select_by_index(inl, invert=True)
    return out

if __name__ == "__main__":
    od = Path(sys.argv[1]); pc = o3d.io.read_point_cloud(str(od / "room_cloud.ply")); p = np.load(od / "poses_kiss.npy")
    r = dict(planes=plane_sigma(pc), path_m=float(np.linalg.norm(np.diff(p[:, :3, 3], axis=0), axis=1).sum()),
             start_end_m=float(np.linalg.norm(p[-1, :3, 3] - p[0, :3, 3])), z_range_m=float(np.ptp(p[:, 2, 3])))
    json.dump(r, open(od / "metrics.json", "w"), indent=1); print(json.dumps(r))
