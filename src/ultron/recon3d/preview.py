"""Headless previews (matplotlib): top-down density + coloured mesh views."""
import sys
from pathlib import Path
import numpy as np, open3d as o3d
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

def render(od):
    od = Path(od); m = o3d.io.read_triangle_mesh(str(od / "room_tsdf_mesh.ply"))
    V, C = np.asarray(m.vertices), np.asarray(m.vertex_colors)
    pc = o3d.io.read_point_cloud(str(od / "room_cloud.ply")); P = np.asarray(pc.points)
    rng = np.random.default_rng(0)
    i = rng.choice(len(V), min(len(V), 600000), replace=False)
    fig, ax = plt.subplots(1, 3, figsize=(24, 8))
    ax[0].hexbin(P[:, 0], P[:, 1], gridsize=400, bins="log", cmap="gray_r"); ax[0].set_title("LiDAR map top-down density")
    o = np.argsort(V[i, 2]); ax[1].scatter(V[i][o, 0], V[i][o, 1], c=C[i][o], s=0.3); ax[1].set_title("TSDF mesh top-down colour")
    j = i[np.abs(V[i, 1] - np.median(V[:, 1])) < 3]; o = np.argsort(-V[j, 1])
    ax[2].scatter(V[j][o, 0], V[j][o, 2], c=C[j][o], s=0.3); ax[2].set_title("side slice (x,z)")
    for a in ax: a.set_aspect("equal")
    plt.tight_layout(); plt.savefig(od / "preview.png", dpi=70)
if __name__ == "__main__": render(sys.argv[1])
