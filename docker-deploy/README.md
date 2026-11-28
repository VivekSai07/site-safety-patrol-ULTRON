# docker-deploy: the ULTRON robot container

Everything needed to build and run the ULTRON stack as one Docker container on the B2's Jetson Orin
(JetPack 6, Ubuntu 22.04). The full guide, covering modes, frames and troubleshooting, is
[docs/ROBOT_CONTAINER.md](../docs/ROBOT_CONTAINER.md).

## What the image holds

- Ubuntu 22.04 + ROS 2 Humble: Nav2, slam_toolbox, pointcloud_to_laserscan, CycloneDDS and Fast DDS, and
  explore_lite (built from source).
- Unitree software, each at a pinned commit ([install_unitree.sh](install_unitree.sh)):
  - unitree_ros2 messages (`unitree_go`, `unitree_api`, `unitree_hg`);
  - unitree_sdk2 (C++), in `/opt/unitree_robotics`;
  - unitree_sdk2py, with CycloneDDS 0.10.2.
- The pipeline's Python: torch with CUDA, ultralytics/YOLOE (weights baked in), FastAPI dashboard, rosbags,
  KISS-ICP.

The repo's code is not copied into the image. The repo is mounted at `/ultron` at run time, so a
`git pull` updates the code without a rebuild.

## Files

| File | What it does |
|---|---|
| `Dockerfile` | the image. Its last step runs `check_image.sh` and fails the build if anything is missing |
| `Dockerfile.dockerignore` | build context = only the files the Dockerfile copies (about 10 kB, not the repo's GBs) |
| `compose.yaml` | how the container runs: host network and IPC, GPU, repo mounted, settings from the environment |
| `robot.sh` | the one command for build, check, up, down, status, logs (`scripts/robot.sh` forwards to it) |
| `install_unitree.sh` | the Unitree layer |
| `check_image.sh` | pass/fail: every ROS package and Python module loads, and torch is a CUDA build |
| `entrypoint.sh`, `fastdds.xml` | container start and the DDS profile |

## Build

All commands run from the repo root, on branch `docker-deploy`.

### A. On the Jetson itself (simplest; about 30-60 min)

```bash
scripts/robot.sh build    # stops at once unless JetPack 6 (L4T R36) and ~30 GB free for Docker
scripts/robot.sh check    # pass/fail, including torch on the GPU
```

### B. On an x86 PC, then copy the image to the Jetson

The image is built for arm64 under QEMU emulation. That is slow: expect hours. It needs about 40 GB free.

```bash
docker run --privileged --rm tonistiigi/binfmt --install arm64   # once per boot: arm64 emulation
scripts/robot.sh build-jetson                                    # writes runs/ultron-robot-jetson.tar.gz
scp runs/ultron-robot-jetson.tar.gz USER@JETSON:~/
```

Then on the Jetson, in the repo (same branch):

```bash
gunzip -c ~/ultron-robot-jetson.tar.gz | docker load
docker tag ultron-robot:humble-arm64 ultron-robot:humble
scripts/robot.sh check
```

A plain `scripts/robot.sh build` on an x86 PC builds an **x86** image. That is useful for testing the stack
on the PC, but it does not run on the Jetson.

## The OpenAI key

The key is not in the repo or in the image. Put it in a file `.env` in the repo root, on whichever machine
runs the container:

```bash
echo 'OPENAI_API_KEY=sk-...' > .env && chmod 600 .env    # .env is git-ignored
```

`robot.sh up` reads it and hands it to the container when it starts. Ask Aravind for the key, sent privately,
not in chat or git. Exporting `OPENAI_API_KEY` in the shell works too, and takes precedence.

## Run

```bash
scripts/robot.sh up manual      # or map / auto. Dashboard on http://<jetson>:8000
scripts/robot.sh status
scripts/robot.sh down
```

The robot moves only in `auto` mode, and only with `ULTRON_MOTION=1`. Read docs/ROBOT_CONTAINER.md and the
hardware gates in AGENTS.md before setting it.

## What has been tested (2026-11-29), and what has not

| Thing | Result |
|---|---|
| Unitree layer on x86 Humble | built and checked: messages load, C++ SDK links and starts DDS, Python SDK pub/sub roundtrip |
| Jetson torch (`torch==2.11.0`, jetson-ai-lab `jp6/cu126`) | libraries read from the wheel: needs cuDSS and OpenBLAS, which the Dockerfile adds |
| Base `nvcr.io/nvidia/l4t-jetpack:r36.4.0` | tag exists |
| Dockerfile lint, compose config, build context | pass |
| Full Jetson build (A or B) | **not run yet**: no Jetson or arm64 emulation was available |
| GPU on the Jetson, memory on an Orin Nano (8 GB shared) | unknown until `check` and `up` run there |

If `build` or `check` fails, send the last 50 lines of output. `check` names each failing package.
