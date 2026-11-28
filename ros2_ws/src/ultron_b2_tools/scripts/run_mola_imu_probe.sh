#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
tools_dir="$repo_root/ros2_ws/src/ultron_b2_tools"
image="${MOLA_IMU_PROBE_IMAGE:-ultron-b2-dev:humble}"
run_id="imu-fusion-proof-$(date -u +%Y%m%dT%H%M%SZ)-$$"
run_dir="$tools_dir/runs/$run_id"

if ! docker image inspect "$image" >/dev/null 2>&1; then
    echo "Required local image not found: $image (no image pull is attempted)." >&2
    exit 2
fi

mkdir -p "$tools_dir/runs"
mkdir "$run_dir"
image_id="$(docker image inspect "$image" --format '{{.Id}}')"
echo "MOLA IMU probe output: $run_dir"
echo "Image: $image ($image_id)"

docker run --rm \
    --network none \
    --read-only \
    --cap-drop=ALL \
    --security-opt=no-new-privileges \
    --pids-limit=128 \
    --user "$(id -u):$(id -g)" \
    --volume "$tools_dir/ultron_b2_tools/mola_imu_probe.py:/probe.py:ro" \
    --volume "$run_dir:/out:rw" \
    --workdir /out \
    --env HOME=/out/home \
    --env ROS_HOME=/out/ros-home \
    --env ROS_LOG_DIR=/out/ros-log \
    --env ROS_DOMAIN_ID=71 \
    --env ROS_LOCALHOST_ONLY=1 \
    --env MOLA_IMAGE_ID="$image_id" \
    --entrypoint /bin/bash \
    "$image" \
    -lc 'source /opt/ros/humble/setup.bash && exec python3 /probe.py --output /out'
