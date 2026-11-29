"""Growing-reconstruction demo video with a numpy z-buffer point-splat renderer (no GPU/GL needed).
Points of the final TSDF mesh are revealed in the order the robot passed them; camera orbits the room."""
import sys, subprocess
from pathlib import Path
import numpy as np, cv2, open3d as o3d
from scipy.spatial import cKDTree

def look_at(eye, c, up=np.array([0, 0, 1.0])):
    f = c - eye; f /= np.linalg.norm(f); r = np.cross(f, up); r /= np.linalg.norm(r); u = np.cross(r, f)
    return np.stack([r, -u, f])  # rows: cam x (right), y (down), z (forward)

def render(P, C, eye, c, W, H, fov=55, bg=(14, 12, 10)):
    Rm = look_at(eye, c); Q = (P - eye) @ Rm.T; z = Q[:, 2]; ok = z > 0.2
    f = 0.5 * W / np.tan(np.radians(fov) / 2)
    u = (f * Q[ok, 0] / z[ok] + W / 2).astype(np.int32); v = (f * Q[ok, 1] / z[ok] + H / 2).astype(np.int32)
    col, zz = C[ok], z[ok]
    img = np.empty((H, W, 3), np.uint8); img[:] = bg; zb = np.full((H, W), np.inf, np.float32)
    o = np.argsort(-zz)  # far first, near overwrite
    u, v, col, zz = u[o], v[o], col[o], zz[o]
    for du in (0, 1):
        for dv in (0, 1):
            uu, vv = u + du, v + dv; k = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
            img[vv[k], uu[k]] = col[k]
    return img

def make(od, W=1280, H=720, n_pts=1_400_000, grow_frames=480, final_frames=300, fps=30):
    od = Path(od); m = o3d.io.read_triangle_mesh(str(od / "room_tsdf_mesh.ply"))
    pc = m.sample_points_uniformly(n_pts); P = np.asarray(pc.points); C = (np.clip(np.asarray(pc.colors), 0, 1) * 255).astype(np.uint8)[:, ::-1]
    s, p = np.load(od / "stamps.npy"), np.load(od / "poses_kiss.npy"); traj = p[:, :3, 3]
    _, j = cKDTree(traj).query(P); reveal = j / len(traj)            # fraction of the run when each point is first near the robot
    lo, hi = np.percentile(P, 1, axis=0), np.percentile(P, 99, axis=0); c = (lo + hi) / 2; c[2] = lo[2] + 0.3
    rad = 0.62 * np.linalg.norm((hi - lo)[:2])
    tmp = od / "splat_frames"; tmp.mkdir(exist_ok=True); n = grow_frames + final_frames
    for k in range(n):
        a = 2 * np.pi * 1.25 * k / n + 0.6; g = min(1.0, k / grow_frames)
        el = 0.75 - 0.25 * max(0, (k - grow_frames) / final_frames)
        eye = c + rad * np.array([np.cos(a), np.sin(a), el])
        sel = reveal <= g
        img = render(P[sel], C[sel], eye, c, W, H)
        i = max(1, int(g * len(traj))); tr = traj[:i]
        Rm = look_at(eye, c); Q = (tr - eye) @ Rm.T; f = 0.5 * W / np.tan(np.radians(55) / 2)
        pts = np.stack([f * Q[:, 0] / Q[:, 2] + W / 2, f * Q[:, 1] / Q[:, 2] + H / 2], 1).astype(np.int32)
        cv2.polylines(img, [pts[Q[:, 2] > 0.2]], False, (40, 150, 255), 2, cv2.LINE_AA)
        if k < grow_frames: cv2.circle(img, tuple(pts[-1]), 8, (60, 60, 255), -1, cv2.LINE_AA)
        txt = "ULTRON  |  3D room reconstruction  |  LiDAR odometry + D455 depth TSDF" ; cv2.putText(img, txt, (24, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(img, ("building... %3d%%" % int(100 * g)) if k < grow_frames else "complete", (24, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (120, 220, 255), 2, cv2.LINE_AA)
        cv2.imwrite(str(tmp / f"{k:05d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    out = od / "demo_reconstruction.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", str(tmp / "%05d.jpg"), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "17", str(out)], check=True)
    return out

if __name__ == "__main__": print(make(sys.argv[1]))
