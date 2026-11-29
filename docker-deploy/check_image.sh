#!/usr/bin/env bash
# Pass/fail check of the robot image: every ROS package and Python module the stack uses loads.
# Runs at the end of the image build (docker-deploy/Dockerfile) and again on the robot with
# `scripts/robot.sh check`, which adds --gpu: torch must then see the GPU and run on it.
# Offline: it talks to no network and no robot.
set +u
source /opt/ros/humble/setup.bash
source /opt/explore_ws/install/setup.bash
source /opt/unitree_ros2/install/setup.bash
set -euo pipefail
PY=${PY:-/venv/bin/python}
fail=0
ok() { echo "  ok    $1"; }
bad() { echo "  FAIL  $1"; fail=1; }

echo "== ROS 2 packages"
for pkg in nav2_bringup slam_toolbox pointcloud_to_laserscan explore_lite rmw_cyclonedds_cpp rmw_fastrtps_cpp \
           unitree_go unitree_api unitree_hg; do
    ros2 pkg prefix "$pkg" >/dev/null 2>&1 && ok "$pkg" || bad "$pkg"
done

echo "== unitree_sdk2 (C++)"
[[ -f /opt/unitree_robotics/lib/cmake/unitree_sdk2/unitree_sdk2Config.cmake ]] && ok "CMake config" || bad "CMake config"

echo "== YOLOE weights"
ls /opt/ultron/models/*.pt >/dev/null 2>&1 && ok "$(cd /opt/ultron/models && ls *.pt | tr '\n' ' ')" || bad "no .pt in /opt/ultron/models"

echo "== Python modules ($PY)"
"$PY" - "${1:-}" <<'PY' || fail=1
import importlib, os, sys
mods = ["rclpy", "unitree_go.msg", "unitree_api.msg", "numpy", "cv2", "PIL", "torch", "torchvision", "ultralytics",
        "clip", "lap", "scipy", "fastapi", "uvicorn", "pydantic", "httpx", "pypdf", "reportlab", "rosbags", "kiss_icp",
        "cyclonedds", "unitree_sdk2py.core.channel", "unitree_sdk2py.b2.sport.sport_client",
        "unitree_sdk2py.b2.front_video.front_video_client"]
if os.path.isdir("/ultron/src"):  # the repo is mounted at run time only, so not during the build
    mods.append("ultron")
bad = 0
for name in mods:
    try:
        importlib.import_module(name); print(f"  ok    {name}")
    except Exception as e:  # noqa: BLE001 - report every failure, not just the first
        print(f"  FAIL  {name}: {type(e).__name__}: {e}"); bad = 1
try:
    import torch
    if torch.version.cuda:
        print(f"  ok    torch {torch.__version__} built for CUDA {torch.version.cuda}")
    else:
        print(f"  FAIL  torch {torch.__version__} is a CPU-only build"); bad = 1
    if sys.argv[1] == "--gpu":
        if torch.cuda.is_available():
            x = torch.ones(256, 256, device="cuda"); y = (x @ x).sum().item()
            print(f"  ok    GPU {torch.cuda.get_device_name(0)}: matmul {y:.0f}")
        else:
            print("  FAIL  torch sees no GPU (nvidia container runtime? scripts/robot.sh picks it when docker has it)"); bad = 1
except Exception as e:  # noqa: BLE001
    print(f"  FAIL  torch check: {e}"); bad = 1
sys.exit(bad)
PY

if [[ $fail == 0 ]]; then echo "IMAGE CHECK PASSED"; else echo "IMAGE CHECK FAILED"; exit 1; fi
