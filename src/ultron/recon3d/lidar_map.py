"""Deskewed accumulated LiDAR map, cleaning, Poisson mesh."""
import sys
from pathlib import Path
import numpy as np, open3d as o3d
from scipy.spatial.transform import Rotation as R, Slerp
from .tsdf import interp_pose

def deskew_scan(d, stamps, poses, h):
    """Transform every point by the pose at its own timestamp."""
    t = d["t"]; xyz = d["xyz"].astype(np.float64)
    ts = np.linspace(t.min(), t.max(), 6); Ts = [interp_pose(stamps, poses, x) for x in ts]
    sl = Slerp(ts, R.from_matrix([T[:3, :3] for T in Ts])); Rp = sl(t).as_matrix()
    tp = np.stack([np.interp(t, ts, [T[0, 3] for T in Ts]), np.interp(t, ts, [T[1, 3] for T in Ts]), np.interp(t, ts, [T[2, 3] for T in Ts])], 1)
    return np.einsum("nij,nj->ni", Rp, xyz) + tp

def build(ing, stamps, poses, voxel=0.02, rmin=0.4, rmax=12.0, every=1):
    idx = np.load(Path(ing) / "clouds_index.npy"); pts, org = [], []
    acc = o3d.geometry.PointCloud()
    for i, (h, _) in enumerate(idx):
        if i % every or not (stamps[0] < h < stamps[-1] - 0.2): continue
        d = np.load(Path(ing) / "clouds" / f"{i:06d}.npz"); r = np.linalg.norm(d["xyz"], axis=1)
        k = (r > rmin) & (r < rmax); d = {a: d[a][k] for a in d.files}
        w = deskew_scan(d, stamps, poses, h)
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(w)); pc = pc.voxel_down_sample(voxel)
        acc += pc; acc = acc.voxel_down_sample(voxel) if i % 50 == 0 else acc
        org.append(interp_pose(stamps, poses, h)[:3, 3])
    acc = acc.voxel_down_sample(voxel)
    acc, _ = acc.remove_statistical_outlier(20, 2.0)
    acc, _ = acc.remove_radius_outlier(6, voxel * 4)
    return acc, np.array(org)

def poisson(pc, org, depth=10, trim=0.03):
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.08, max_nn=40))
    pc.orient_normals_consistent_tangent_plane(15) if len(pc.points) < 3e5 else None
    P = np.asarray(pc.points); N = np.asarray(pc.normals)
    # orient toward nearest trajectory point
    from scipy.spatial import cKDTree
    _, j = cKDTree(org).query(P); v = org[j] - P
    flip = (N * v).sum(1) < 0; N[flip] *= -1; pc.normals = o3d.utility.Vector3dVector(N)
    mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=depth)
    dens = np.asarray(dens); mesh.remove_vertices_by_mask(dens < np.quantile(dens, trim))
    # drop faces far from any measured point
    V = np.asarray(mesh.vertices); dd, _ = cKDTree(P).query(V); mesh.remove_vertices_by_mask(dd > 0.10)
    mesh.compute_vertex_normals(); return mesh

if __name__ == "__main__":
    ing, od = sys.argv[1], Path(sys.argv[2]); prof = float(sys.argv[3]) if len(sys.argv) > 3 else 0.02
    s, p = np.load(od / "stamps.npy"), np.load(od / "poses_kiss.npy")
    pc, org = build(ing, s, p, voxel=prof)
    o3d.io.write_point_cloud(str(od / "room_cloud.ply"), pc)
    m = poisson(pc, org); o3d.io.write_triangle_mesh(str(od / "room_poisson_mesh.ply"), m)
    print("points", len(pc.points), "tris", len(m.triangles))
