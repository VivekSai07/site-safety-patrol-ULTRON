"""Export sharp keyframes + LiDAR-odometry poses as a COLMAP text model seeded with the LiDAR map (for 3DGS)."""
import json, sys
from pathlib import Path
import numpy as np, cv2, open3d as o3d
from scipy.spatial.transform import Rotation as R
from .tsdf import interp_pose

def blur(img): return cv2.Laplacian(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()

def select_keyframes(poses_cam, blurs, min_dist=0.15, min_ang_deg=7.0, max_n=400, min_blur=40.0):
    keep, last = [], None
    for i, (T, b) in enumerate(zip(poses_cam, blurs)):
        if b < min_blur: continue
        if last is not None:
            d = np.linalg.norm(T[:3, 3] - last[:3, 3])
            a = np.degrees(np.linalg.norm(R.from_matrix(last[:3, :3].T @ T[:3, :3]).as_rotvec()))
            if d < min_dist and a < min_ang_deg: continue
        keep.append(i); last = T
    if len(keep) > max_n: keep = [keep[int(k)] for k in np.linspace(0, len(keep) - 1, max_n)]
    return keep

def export(ing, od, T_lidar_cam, cam_off=0.0, scale=1.0, max_n=400, seed_n=300000):
    ing, od = Path(ing), Path(od); out = od / "colmap"; (out / "images").mkdir(parents=True, exist_ok=True); (out / "sparse/0").mkdir(parents=True, exist_ok=True)
    meta = json.load(open(ing / "ingest.json")); fi = json.load(open(ing / "frames_index.json"))
    K = np.array(meta["infos"]["rgb"]["K"]).reshape(3, 3); D = np.array(meta["infos"]["rgb"]["D"])
    w, h = meta["infos"]["rgb"]["w"], meta["infos"]["rgb"]["h"]
    s, p = np.load(od / "stamps.npy"), np.load(od / "poses_kiss.npy")
    fr = [x for x in fi["rgb"] if s[0] < x[0] + cam_off < s[-1]]
    imgs, bl, Tc = [], [], []
    for x in fr:
        im = cv2.imread(str(ing / x[2])); imgs.append(x); bl.append(blur(cv2.resize(im, (w // 2, h // 2)))); Tc.append(interp_pose(s, p, x[0] + cam_off) @ T_lidar_cam)
    keep = select_keyframes(Tc, bl, max_n=max_n)
    nK, _ = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 0)
    W, H = int(w * scale), int(h * scale); S = np.diag([scale, scale, 1.0]); nK = S @ nK
    lines = []
    for n, i in enumerate(keep, 1):
        im = cv2.undistort(cv2.imread(str(ing / imgs[i][2])), K, D, None, np.linalg.inv(S) @ nK) if False else cv2.undistort(cv2.imread(str(ing / imgs[i][2])), K, D, None, cv2.getOptimalNewCameraMatrix(K, D, (w, h), 0)[0])
        im = cv2.resize(im, (W, H)); name = f"{n:05d}.jpg"; cv2.imwrite(str(out / "images" / name), im)
        Tcw = np.linalg.inv(Tc[i]); q = R.from_matrix(Tcw[:3, :3]).as_quat()  # xyzw
        t = Tcw[:3, 3]; lines.append(f"{n} {q[3]} {q[0]} {q[1]} {q[2]} {t[0]} {t[1]} {t[2]} 1 {name}\n\n")
    open(out / "sparse/0/cameras.txt", "w").write(f"1 PINHOLE {W} {H} {nK[0,0]} {nK[1,1]} {nK[0,2]} {nK[1,2]}\n")
    open(out / "sparse/0/images.txt", "w").write("".join(lines))
    pc = o3d.io.read_point_cloud(str(od / "room_cloud.ply"))
    if len(pc.points) > seed_n: pc = pc.random_down_sample(seed_n / len(pc.points))
    P = np.asarray(pc.points); C = (np.asarray(pc.colors) * 255).astype(int) if pc.has_colors() else np.full((len(P), 3), 128)
    with open(out / "sparse/0/points3D.txt", "w") as f:
        for k, (a, c) in enumerate(zip(P, C), 1): f.write(f"{k} {a[0]} {a[1]} {a[2]} {c[0]} {c[1]} {c[2]} 0\n")
    return len(keep), len(P)

if __name__ == "__main__":
    od = Path(sys.argv[2]); T = np.array(json.load(open("config/robot/camera_mount.json"))["T_lidar_cam"])
    print(export(sys.argv[1], od, T, scale=float(sys.argv[3]) if len(sys.argv) > 3 else 1.0, max_n=int(sys.argv[4]) if len(sys.argv) > 4 else 400))
