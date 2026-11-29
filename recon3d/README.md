# recon3d — realistic 3D room reconstruction from B2 bags

Offline pipeline (no ROS install needed): `.db3.zstd` bag → ingest → KISS-ICP odometry (per-point deskew) →
deskewed LiDAR map + Poisson mesh, and (bags with depth) coloured D455 TSDF mesh → COLMAP export for 3DGS.

## Run (laptop or workstation)
```bash
make venv                                   # or: make images (Docker, recon3d/docker/py.Dockerfile)
make all BAG=/mnt/ultron/<bag_dir>          # decompress to /mnt/OM/recon_tmp, outputs to /mnt/OM/recon_out/<bag>
make preview BAG=... ; make test
make splat-export BAG=...                   # COLMAP model seeded with the LiDAR map -> train 3DGS (gs.Dockerfile)
```
Per bag the output dir has: `room_cloud.ply`, `room_poisson_mesh.ply`, `room_tsdf_mesh.ply` (depth bags),
`traj_kiss.tum`, `timesync.json`, `metrics.json`, `preview.png`, `colmap/`.
New bags: add to `config/bags.yaml`, run `make all`. Disk: a bag needs ~2.5x its `.zstd` size temporarily.
Workstation (48 GB GPU): use `config/profiles/workstation.yaml` values (1 cm voxels, step 1) and train 3DGS from `colmap/`.

## Findings that shaped the pipeline
- `/scan_cloud` has per-point `timestamp` (absolute, 0.1 s span) and `ring`; used for deskew.
  Indoor median range is 1.7 m, so the stack's `blind 1.5` / `min_range 1.0` discard about half of each scan; we use 0.4 m.
- IMU↔LiDAR offset from angular-rate correlation: **+0.118 s** (segments 0.086–0.126; broad peak). Matches the 0.117 s
  in FAST-LIO's `relios.yaml`. Estimated but not applied to KISS-ICP (it does not use the IMU).
- LiDAR→camera extrinsic: `config/robot/camera_mount.json` (depth-ICP measured). No camera↔LiDAR time offset estimated (0 assumed).
- `patrol_*` has no depth/tf_static → LiDAR mesh only.

## Not done / not validated
- FAST-LIO2, MOLA, RTAB-Map back-ends: Dockerfile only (`docker/ros.Dockerfile`), not built or benchmarked.
- No loop closure; no `direct_visual_lidar_calibration` run (needs Docker + static windows); camera colour alignment is unverified
  by a projection overlay beyond the visual TSDF preview.
- 3DGS: COLMAP export done (150 keyframes at 640x360 for `all`); training not run (4 GB laptop GPU) — do on the workstation.
- An IMU-gravity levelling of poses was tried and made z-drift worse; removed.

## Results (laptop profile, KISS-ICP poses, no loop closure)
| bag | scans | path | start–end gap | z range | floor-plane σ | meshes |
|---|---|---|---|---|---|---|
| all_20261128_214907 | 2656 | 90.5 m | 6.44 m (not a loop) | 0.44 m | 2.2–2.9 cm | Poisson (5.9M tris), TSDF (1.0M tris, 2653 depth frames) |
| bag01 | 4913 | 118.9 m | 3.80 m | 0.69 m | 2.8–2.9 cm | Poisson (17M tris), TSDF (1.5M tris, 4962 frames) |
| patrol_20261129_051438 | 2627 | 73.4 m | 0.29 m | 0.31 m | 2.7–2.9 cm | Poisson only (no depth) |
Outputs live in `/mnt/OM/recon_out/<bag>/` (not in git). Floor σ of ~2.8 cm is above the 1.5 cm target: residual
LiDAR-only drift/ghosting is visible as thick walls in the top-down density. Next step is loop closure (KISS-SLAM/RTAB-Map).

## Demo outputs
- `python -m ultron.recon3d.splat_video <out/bag>` → `demo_reconstruction.mp4`: room grows in the order the robot passed it, orbiting camera
  (numpy z-buffer splatting; Open3D's offscreen Filament renderer drew nothing for meshes this size on this machine).
- `python -m ultron.recon3d.viewer <out/bag>...` → `room_viewer.html`: self-contained three.js viewer (orbit/zoom/pan, T = trajectory, R = reset).
  Open it in Chrome/Firefox; needs internet for the three.js script from cdnjs/jsdelivr.
