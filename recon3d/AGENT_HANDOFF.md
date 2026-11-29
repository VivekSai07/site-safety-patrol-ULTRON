# recon3d agent handoff — run the 3D room reconstruction on a stronger PC and make a demo video

**Paste the "Prompt" section below into Claude Code on the new machine.** Everything else in this file is the
reference the agent needs. Written 2026-11-29 from the laptop run (RTX 3050 4 GB, 16 GB RAM).

---

## Prompt (copy-paste)

> You are on a PC with an 8 GB NVIDIA GPU and 32 GB RAM (a 48 GB-VRAM workstation is reachable if needed).
> In the repo `site-safety-patrol-ULTRON`, run `git fetch origin && git switch om/room-recon3d`, then read
> `recon3d/AGENT_HANDOFF.md` and `recon3d/README.md` fully before doing anything.
> Goal: run the recon3d pipeline on the B2 bags at higher quality than the laptop run and produce a polished
> demo: (1) a 1080p (or 4K) video in which the room reconstruction grows along the robot path and then orbits
> the finished room, and (2) an interactive viewer of the best mesh. Use the "Higher-quality settings" and
> "Demo video" sections. Work autonomously; check every output by looking at sample frames before calling it
> done. Do not push data, meshes or videos to git (only code/doc changes). Commit with the repo's git identity,
> no AI attribution trailers. At the end report: output paths, metrics (`metrics.json`), what improved vs the
> laptop numbers in this file, and anything that failed.

---

## 1. Data you need on this machine

| Item | Laptop path | Notes |
|---|---|---|
| Bag `all_20261128_214907` | `/mnt/ultron/all_20261128_214907/` | 271 s, 12.7 GB `.db3.zstd`; LiDAR+IMU+RGB+**depth**. Best demo bag (room seen well). |
| Bag `bag01` | `/mnt/ultron/bag01/` | 541 s, 24 GB `.db3.zstd`; LiDAR+IMU+RGB+**depth**+robot `/odom`. Biggest coverage. |
| Bag `patrol_20261129_051438` | `/mnt/ultron/patrol_20261129_051438/` | 263 s, 9.8 GB; **no depth, no tf_static** → LiDAR-only mesh; best loop (0.29 m gap). |
| Sensor docs | `/mnt/ultron/calibration.zip` | Intrinsics + candidate extrinsics; summarised in §4. |
| Already-ingested outputs (optional shortcut) | `/mnt/OM/recon_out/<bag>/ingest/` | 3–10 GB per bag. Copying `ingest/` + `stamps.npy` + `poses_kiss.npy` skips decompress+ingest+odometry. |

Each bag dir holds `<name>_0.db3.zstd` + `metadata.yaml` (whole-file zstd). Copy them, e.g.
`rsync -a --progress laptop:/mnt/ultron/bag01 /data/bags/`. Disk: decompression needs ~2.5× the `.zstd`
size temporarily (bag01 ≈ 60 GB), output ≈ 0.4×.

**Do not copy** `/mnt/ultron/hackathon_bundle_*` into the repo: `RoboTUNN_src/ros_command.txt` contains plaintext
Wi-Fi/eduroam/HPC credentials.

## 2. Setup

```bash
cd site-safety-patrol-ULTRON && git switch om/room-recon3d
python3 -m venv --system-site-packages ~/recon_venv
~/recon_venv/bin/pip install -r recon3d/requirements.txt   # numpy, scipy, rosbags, open3d 0.20, opencv, kiss-icp, matplotlib
~/recon_venv/bin/pip install --force-reinstall --no-deps matplotlib   # if system matplotlib was built for old numpy
export RECON_PY=~/recon_venv/bin/python PYTHONPATH=$PWD/src
PYTHONPATH=src $RECON_PY -m unittest discover -s tests/recon3d -t .   # 5 tests must pass
```
No ROS install is needed (bags are read with `rosbags`). `zstd` and `ffmpeg` must be on PATH.

## 3. Pipeline (what exists, in order)

`recon3d/run_bag.sh <bag_dir> <tmp_root> <out_root>` runs everything below and skips finished stages:

| Stage | Module | Output |
|---|---|---|
| decompress + fix `metadata.yaml` (compression → '') | `run_bag.sh` | temp `.db3`, deleted after ingest |
| ingest | `ultron.recon3d.ingest <bag> <out>/ingest 10` | `clouds/*.npz` (xyz,i,ring,t), `imu.npy`, `rgb/*.jpg` (10 fps cap), `depth/*.png` (all), `frames_index.json`, `ingest.json` (intrinsics, tf_static) |
| LiDAR odometry | `ultron.recon3d.odom` | KISS-ICP with per-point deskew, `min_range 0.4`, `max_range 15`, voxel 0.1 → `poses_kiss.npy`, `stamps.npy`, `traj_kiss.tum` |
| LiDAR map + Poisson | `ultron.recon3d.lidar_map <ing> <out> <voxel>` | `room_cloud.ply`, `room_poisson_mesh.ply` |
| depth TSDF (bags with depth) | `ultron.recon3d.tsdf` | `room_tsdf_mesh.ply` (coloured; **the demo mesh**) |
| metrics | `ultron.recon3d.metrics <out>` | `metrics.json` (floor-plane σ, path, start–end gap, z range) |
| preview | `ultron.recon3d.preview <out>` | `preview.png` (top-down + side slice) |
| demo video | `ultron.recon3d.splat_video` | `demo_reconstruction.mp4` |
| interactive viewer | `ultron.recon3d.viewer <out>...` | `room_viewer.html` (three.js, self-contained) |
| 3DGS export | `ultron.recon3d.export_colmap <ing> <out> <scale> <max_imgs>` | `colmap/` (PINHOLE, undistorted, LiDAR seed points) |
| time offset (analysis) | `ultron.recon3d.timesync` | IMU↔LiDAR offset estimator (+0.118 s found; not applied) |

Run: `recon3d/run_bag.sh /data/bags/all_20261128_214907 /data/recon_tmp /data/recon_out`.

## 4. Sensor facts (verified from the bags)

- LiDAR RS-Helios-32 `/scan_cloud` 10 Hz, ~39k pts, fields `x y z intensity(f32) ring(u16) timestamp(f64 absolute)`,
  point_step 26, header = first point, 0.1 s span. Indoor median range **1.7 m** → never use `min_range ≥ 1` or FAST-LIO `blind 1.5`.
- IMU Xsens MTi-680 `/imu/data` 100 Hz, m/s², +z up, covariances 0. `/tf` only has `world→imu_link` (orientation).
- Camera D455 colour 1280×720 rgb8 (`head_color_optical_frame`), depth 848×480 16UC1 mm. **Read intrinsics per bag**
  (`ingest.json`): `all` colour fx=646.27 but `calibration.zip` says 643.64.
- `/tf_static` has only the RealSense chain (`head_link→head_color_frame` t=(−0.0003,−0.0591,0)). **No lidar/imu/camera edge.**
- LiDAR→camera: `config/robot/camera_mount.json` `T_lidar_cam` (depth-ICP measured, maps colour-optical → lidar). Used by TSDF.
- LiDAR↔IMU: FAST-LIO `relios.yaml` t=[0.342,0,0.179], R=I, offset −0.117302 s (unverified). Our correlation estimate +0.118 s (broad peak).
- Receive−header lag: LiDAR +0.117 s, camera +0.057 s, IMU −0.029 s.

## 5. Laptop results (baseline to beat)

| bag | path | start–end | z range | floor σ | meshes |
|---|---|---|---|---|---|
| all | 90.5 m | 6.44 m (not a loop) | 0.44 m | 2.2–2.9 cm | TSDF 2.5 cm voxel, 1.0M tris |
| bag01 | 118.9 m | 3.80 m | 0.69 m | 2.8–2.9 cm | TSDF 2.5 cm, 1.5M tris |
| patrol | 73.4 m | 0.29 m | 0.31 m | 2.7–2.9 cm | Poisson only |

Timings (laptop): ingest 2–4 min, odometry 6–12 min (CPU-bound), LiDAR map 3–5 min, TSDF 3–20 min, video 0.6 s/frame.

## 6. Pitfalls already hit (do not rediscover)

1. **Open3D 0.20 legacy `ScalableTSDFVolume` returns empty meshes**, even for a synthetic plane. `tsdf.py` uses the
   tensor `VoxelBlockGrid` with **uint16 depth + uint8 colour** (float32+uint8 is rejected).
2. `VoxelBlockGrid` capacity: 200k blocks OOMed a 4 GB GPU. On 8 GB use `device="CUDA:0"`, `cap≈80000` at 1 cm;
   fall back to `CPU:0` (32 GB RAM is plenty) if CUDA OOMs.
3. **Open3D offscreen (Filament) rendered nothing** for meshes > a few thousand vertices (sphere fine; chunking and
   flushing didn't help). Don't sink time there; `splat_video.py` uses a numpy z-buffer splat renderer instead.
   Creating two `OffscreenRenderer`s in one process aborts with a Filament PreconditionPanic.
4. `rosbags` needs `default_typestore=get_typestore(Stores.ROS2_HUMBLE)` (bags carry no type definitions).
   RealSense `Metadata`/`Extrinsics` types are not in the store; they are skipped.
5. Depth→colour transform: body→optical is `x_o=-y_b, y_o=-z_b, z_o=x_b`; depth-frame pose =
   `T_world_lidar · T_lidar_cam · T_color_depth` (not its inverse). Unit test covers the baseline sign.
6. IMU gravity levelling of the KISS poses (IMU roll/pitch + KISS yaw) made z-drift **worse** (0.44→0.82 m) because the
   IMU↔LiDAR rotation is unmeasured (hand-eye hint: ~6.5° yaw). Don't re-add without fixing the mount rotation.
7. `pgrep -f <name>` inside a wait loop matches the loop itself; check the output file with `ffprobe` instead.

## 7. Higher-quality settings for this PC

Apply in this order; re-run `metrics` and look at `preview.png` after each:
1. **TSDF detail:** in `tsdf.py __main__` use `voxel=0.01`, `step=1`, `device="CUDA:0"`, `cap=80000` (or CPU), `max_depth=3.0`.
   Expect 5–10M triangles. Keep the 2.5 cm mesh as a fallback.
2. **Mesh cleanup before rendering:** drop connected components < 500 triangles (`cluster_connected_triangles`), then
   `filter_smooth_taubin(5)`; this removes the floating glass/reflection blobs seen at the room edges.
3. **Loop closure (biggest geometric gain, optional if time):** run KISS-SLAM (`pip install kiss-slam==0.0.2`, see
   `run_slam3d.py` on `origin/sahil/sim-slam-nav2`) on the same clouds, replace `poses_kiss.npy` with the optimised
   poses, rebuild the map/TSDF. Success = thinner walls (floor σ < 2 cm) and smaller start–end gap on `bag01`.
4. **Odometry:** `odom.py` voxel 0.1 → 0.05 is affordable here; compare `metrics.json` before keeping it.

## 8. Demo video (main deliverable)

Baseline: `/mnt/OM/recon_out/all/demo_reconstruction.mp4` on the laptop (1280×720, 20 s, 600 frames, 1.6M points).

```bash
PYTHONPATH=src $RECON_PY -c "from ultron.recon3d.splat_video import make; print(make('/data/recon_out/all_20261128_214907', W=1920, H=1080, n_pts=4_000_000, grow_frames=600, final_frames=360))"
```
Upgrades, in priority order:
1. 1920×1080, 3–5M points (sampled from the 1 cm TSDF mesh), 2×2 splat → fewer holes; 30–40 s length.
2. Run it for **`bag01`** too (largest area), and optionally stitch `all` + `bag01` with a title card (ffmpeg concat).
3. Better look (optional, pick one): (a) render the real shaded mesh in **Blender** (`bpy`, vertex-colour material,
   camera keyframed on the same orbit, Cycles/Eevee 1080p) — best quality; (b) `pyrender` with EGL; (c) keep the splat
   renderer but add simple Lambert shading from vertex normals (`m.compute_vertex_normals()`, sample normals with the points).
4. Grow order: points are revealed by nearest trajectory index (`reveal` in `splat_video.py`). For a truer "fusion"
   look, reveal by the time of the first depth frame that saw each point.
Check: extract 4 frames (e.g. 10/40/70/100 %) into a contact sheet and look at it before finishing.

## 9. Interactive viewer

`PYTHONPATH=src $RECON_PY -m ultron.recon3d.viewer /data/recon_out/<bag>` → `room_viewer.html` (450k triangles,
~12 MB, three.js from cdnjs/jsdelivr; orbit/zoom/pan, T trajectory, R reset). Raise `target_tris` to ~1.5M for a local
demo
(file ~40 MB). Also hand over `room_tsdf_mesh.ply` for MeshLab/CloudCompare as the offline backup.

## 10. Not done yet (only if time remains)

FAST-LIO2 / MOLA / RTAB-Map backends (`recon3d/docker/ros.Dockerfile`, unbuilt), `direct_visual_lidar_calibration`,
camera↔LiDAR time offset, 3DGS training from `colmap/` (`recon3d/docker/gs.Dockerfile`; on 8 GB use
`export_colmap ... 0.5 300` and nerfstudio `splatfacto`; full res on the 48 GB workstation).
