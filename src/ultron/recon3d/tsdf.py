"""Fuse D455 depth+colour into a coloured TSDF mesh using lidar-odometry poses."""
import json, sys
from pathlib import Path
import numpy as np, cv2, open3d as o3d
from scipy.spatial.transform import Rotation as R, Slerp

# depth optical -> colour optical (factory, from bag tf; body->optical conjugated)
_Rop = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # body->optical columns: x_o = -y_b ...
def depth_to_color(tf_static):
    t = {x["child"]: x for x in tf_static}
    c = t["head_color_frame"]
    Rb = R.from_quat(c["q"]).as_matrix(); tb = np.array(c["t"])
    Rm = _Rop.T  # body->optical: x_o=-y_b, y_o=-z_b, z_o=x_b
    # head_link->colour body is pose of colour in depth(=head) body; colour-from-depth = inverse
    Tb = np.eye(4); Tb[:3, :3] = Rb; Tb[:3, 3] = tb; Ti = np.linalg.inv(Tb)
    Tm = np.eye(4); Tm[:3, :3] = Rm
    return Tm @ Ti @ np.linalg.inv(Tm)

def interp_pose(stamps, poses, t):
    i = np.clip(np.searchsorted(stamps, t) - 1, 0, len(stamps) - 2)
    a = (t - stamps[i]) / (stamps[i + 1] - stamps[i]); a = float(np.clip(a, 0, 1))
    T = np.eye(4)
    T[:3, 3] = (1 - a) * poses[i, :3, 3] + a * poses[i + 1, :3, 3]
    T[:3, :3] = Slerp([0, 1], R.from_matrix([poses[i, :3, :3], poses[i + 1, :3, :3]]))(a).as_matrix()
    return T

def build(ing, stamps, poses, T_lidar_cam, cam_off=0.0, voxel=0.02, step=3, max_depth=3.5, out=None, device="CPU:0", cap=60000, callback=None, every=0):
    ing = Path(ing); meta = json.load(open(ing / "ingest.json")); fi = json.load(open(ing / "frames_index.json"))
    Kc, Kd = np.array(meta["infos"]["rgb"]["K"]).reshape(3, 3), np.array(meta["infos"]["depth"]["K"]).reshape(3, 3)
    wd, hd = meta["infos"]["depth"]["w"], meta["infos"]["depth"]["h"]
    Dc = np.array(meta["infos"]["rgb"]["D"])
    T_cd = depth_to_color(meta["tf_static"])           # colour <- depth
    rgb_t = np.array([x[0] for x in fi["rgb"]])
    dev = o3d.core.Device(device)
    vbg = o3d.t.geometry.VoxelBlockGrid(("tsdf", "weight", "color"), (o3d.core.Dtype.Float32, o3d.core.Dtype.Float32, o3d.core.Dtype.Float32),
                                        ((1), (1), (3)), voxel, 16, cap, dev)
    K = o3d.core.Tensor(Kd, o3d.core.Dtype.Float64)
    u, v = np.meshgrid(np.arange(wd), np.arange(hd)); n = 0
    for k, (h, _, fn) in enumerate(fi["depth"]):
        if k % step or not (stamps[0] < h + cam_off < stamps[-1]): continue
        j = int(np.abs(rgb_t - h).argmin())
        if abs(rgb_t[j] - h) > 0.05: continue
        dmm = cv2.imread(str(ing / fn), cv2.IMREAD_UNCHANGED)
        rgb = cv2.undistort(cv2.cvtColor(cv2.imread(str(ing / fi["rgb"][j][2])), cv2.COLOR_BGR2RGB), Kc, Dc)
        z = dmm.astype(np.float32) * 0.001
        P = np.stack([(u - Kd[0, 2]) * z / Kd[0, 0], (v - Kd[1, 2]) * z / Kd[1, 1], z], -1)
        Pc = P @ T_cd[:3, :3].T + T_cd[:3, 3]
        mx = (Kc[0, 0] * Pc[..., 0] / np.maximum(Pc[..., 2], 1e-3) + Kc[0, 2]).astype(np.float32)
        my = (Kc[1, 1] * Pc[..., 1] / np.maximum(Pc[..., 2], 1e-3) + Kc[1, 2]).astype(np.float32)
        col = cv2.remap(rgb, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        dmm[(z < 0.2) | (z > max_depth)] = 0
        T_wd = interp_pose(stamps, poses, h + cam_off) @ T_lidar_cam @ T_cd
        E = o3d.core.Tensor(np.linalg.inv(T_wd), o3d.core.Dtype.Float64)
        dep = o3d.t.geometry.Image(o3d.core.Tensor(dmm[:, :, None], device=dev))
        colr = o3d.t.geometry.Image(o3d.core.Tensor(np.ascontiguousarray(col), device=dev))
        fc = vbg.compute_unique_block_coordinates(dep, K, E, 1000.0, max_depth)
        vbg.integrate(fc, dep, colr, K, E, 1000.0, max_depth); n += 1
        if callback and every and n % every == 0:
            callback(n, h, lambda: vbg.extract_triangle_mesh(weight_threshold=3).to_legacy())
    mesh = vbg.extract_triangle_mesh(weight_threshold=3).to_legacy(); mesh.compute_vertex_normals()
    if out: o3d.io.write_triangle_mesh(str(out), mesh)
    return mesh, n

if __name__ == "__main__":
    ing, od = sys.argv[1], Path(sys.argv[2])
    off = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    s, p = np.load(od / "stamps.npy"), np.load(od / "poses_kiss.npy")
    T = np.array(json.load(open("config/robot/camera_mount.json"))["T_lidar_cam"])
    m, n = build(ing, s, p, T, off, voxel=0.025, step=3, out=od / "room_tsdf_mesh.ply")
    print("frames", n, "tris", len(m.triangles))
