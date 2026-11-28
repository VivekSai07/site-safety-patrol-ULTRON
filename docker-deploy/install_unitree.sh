#!/usr/bin/env bash
# Unitree's software for the robot image (docker-deploy/Dockerfile), each pinned to a commit:
#   - unitree_ros2: the unitree_go / unitree_api / unitree_hg ROS 2 messages (/lowstate, /api/sport/request, ...),
#     built against Humble into /opt/unitree_ros2 (the entrypoint sources it).
#   - unitree_sdk2 (C++): headers, static library and CMake config in /opt/unitree_robotics, for find_package().
#     Its bundled libddsc is NOT put on the library path: ROS's CycloneDDS must stay the one ROS nodes load.
#   - unitree_sdk2py (Python, used by src/ultron/motion.py, protocol/sources.py, scripts/b2_motion_bridge.py):
#     needs the `cyclonedds` Python package 0.10.2, which builds against CycloneDDS C 0.10.2 in /opt/cyclonedds
#     (CYCLONEDDS_HOME, set in the Dockerfile). Built from source on every architecture, so an x86 test build
#     exercises the same path as the Jetson. Installed with --no-deps: its opencv-python would clash with the
#     image's opencv-python-headless (both are `cv2`).
# Usage (as root, during the image build): install_unitree.sh PIP   e.g. /venv/bin/pip
set -euo pipefail
PIP=${1:?usage: install_unitree.sh PIP}
UNITREE_ROS2_COMMIT=${UNITREE_ROS2_COMMIT:-668d1ec5a05d1c38d3306bdca7d59f2ba3581a88}      # master, 2026-07-02
UNITREE_SDK2_COMMIT=${UNITREE_SDK2_COMMIT:-b7fec6020eb93d4c059a6edf19905e12a75a8d3d}      # main, 2026-11-19
UNITREE_SDK2PY_COMMIT=${UNITREE_SDK2PY_COMMIT:-814556d15970dd2ecf1c9984e845ca02ab07e206}  # master, 2026-09-21
CYCLONEDDS_TAG=0.10.2                                                                       # what unitree_sdk2py pins
CYCLONEDDS_HOME=${CYCLONEDDS_HOME:-/opt/cyclonedds}

fetch() {  # fetch URL COMMIT DIR: one commit, no history
    mkdir -p "$3" && git -C "$3" init -q && git -C "$3" remote add origin "$1" &&
        git -C "$3" fetch -q --depth 1 origin "$2" && git -C "$3" checkout -q FETCH_HEAD
}
SRC=$(mktemp -d)

apt-get update
apt-get install -y --no-install-recommends ros-humble-rosidl-generator-dds-idl cmake build-essential git
rm -rf /var/lib/apt/lists/*

# unitree_ros2 messages
fetch https://github.com/unitreerobotics/unitree_ros2.git "$UNITREE_ROS2_COMMIT" "$SRC/unitree_ros2"
mkdir -p /opt/unitree_ros2/src && cp -r "$SRC/unitree_ros2/cyclonedds_ws/src/unitree" /opt/unitree_ros2/src/
(
    set +u; source /opt/ros/humble/setup.bash; set -u
    cd /opt/unitree_ros2 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
)
rm -rf /opt/unitree_ros2/build /opt/unitree_ros2/log

# unitree_sdk2 (C++)
fetch https://github.com/unitreerobotics/unitree_sdk2.git "$UNITREE_SDK2_COMMIT" "$SRC/unitree_sdk2"
cmake -S "$SRC/unitree_sdk2" -B "$SRC/unitree_sdk2/build" -DBUILD_EXAMPLES=OFF -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
cmake --build "$SRC/unitree_sdk2/build" --target install -j"$(nproc)"

# CycloneDDS C 0.10.2, then the cyclonedds Python package and unitree_sdk2py. Not built with ROS sourced
# (Unitree's note: ROS's own CycloneDDS on the paths breaks this build).
git clone -q --depth 1 -b "$CYCLONEDDS_TAG" https://github.com/eclipse-cyclonedds/cyclonedds.git "$SRC/cyclonedds"
cmake -S "$SRC/cyclonedds" -B "$SRC/cyclonedds/build" -DCMAKE_INSTALL_PREFIX="$CYCLONEDDS_HOME" \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DENABLE_SHM=OFF
cmake --build "$SRC/cyclonedds/build" --target install -j"$(nproc)"
CYCLONEDDS_HOME=$CYCLONEDDS_HOME "$PIP" install --no-cache-dir --no-binary cyclonedds "cyclonedds==$CYCLONEDDS_TAG"
"$PIP" install --no-cache-dir --no-deps \
    "unitree_sdk2py @ git+https://github.com/unitreerobotics/unitree_sdk2_python.git@$UNITREE_SDK2PY_COMMIT"

rm -rf "$SRC"
chmod -R a+rX /opt/unitree_ros2 /opt/unitree_robotics "$CYCLONEDDS_HOME"
