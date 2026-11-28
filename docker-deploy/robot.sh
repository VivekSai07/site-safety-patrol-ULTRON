#!/usr/bin/env bash
# The whole ULTRON stack on the robot, in one container (docker-deploy/). Run on the B2's computer, in the repo.
#
#   scripts/robot.sh build               build the image (once, and after a Dockerfile change; git pull needs none)
#   scripts/robot.sh build-jetson [OUT]  on an x86 PC: build the Jetson image under emulation, save it to a file
#   scripts/robot.sh up [MODE]           start: manual (default) | map | auto      (see below)
#   scripts/robot.sh down                stop everything
#   scripts/robot.sh status              what runs, and whether the robot's topics arrive
#   scripts/robot.sh logs [NAME] [-f]    a process's log (dashboard bridge odometry nav pipeline relay motion);
#                                        without NAME: the launcher's log and the list
#   scripts/robot.sh check               pass/fail: every package loads and torch runs on the GPU (after build)
#   scripts/robot.sh shell               a shell inside the container (ROS sourced)
#   scripts/robot.sh play BAG [RATE]     test without the robot: play a recorded bag into the running stack
#                                        (for map/auto start the stack with ULTRON_SIM_TIME=1: the bag's clock)
#
# Modes:
#   manual  dashboard, camera relay, pipeline. The operator drives by remote; the dashboard shows objects,
#           ladder sheets and what to look at next.
#   map     manual + lidar odometry + SLAM: a live map and the robot's pose on the dashboard.
#   auto    map + Nav2 + explore_lite: Start exploration on the dashboard. The robot moves only with
#           ULTRON_MOTION=1 (the motion bridge); the remote controller always takes over.
#
# Environment: OPENAI_API_KEY (needed for the pipeline), ROS_DOMAIN_ID / RMW_IMPLEMENTATION (as the robot's
# drivers), DASHBOARD_PORT (8000), MISSION, SITE, ULTRON_MOTION, ULTRON_BASE (build: the Jetson's L4T image).
# Details: docs/ROBOT_CONTAINER.md
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE=(docker compose -f "$REPO/docker-deploy/compose.yaml")
export ULTRON_UID=$(id -u) ULTRON_GID=$(id -g)
# The OpenAI key: an exported OPENAI_API_KEY wins, else the line OPENAI_API_KEY=sk-... in the repo's .env (git-ignored;
# copy it to the robot by hand, chmod 600). Read as data, never sourced. It reaches the container when it starts,
# never the image, so a pushed or shared image carries no key.
ULTRON_ENV_FILE=${ULTRON_ENV_FILE:-$REPO/.env}
if [[ -z ${OPENAI_API_KEY:-} && -r $ULTRON_ENV_FILE ]]; then
    key=$(grep -m1 -E '^[[:space:]]*(export[[:space:]]+)?OPENAI_API_KEY=' "$ULTRON_ENV_FILE" | cut -d= -f2- | tr -d "\"' \r\t" || true)
    [[ -n $key ]] && export OPENAI_API_KEY=$key
    unset key
fi
export ULTRON_RUNS_DIR=${ULTRON_RUNS_DIR:-$REPO/runs}
mkdir -p "$ULTRON_RUNS_DIR/robot/logs"
if docker info --format '{{range $k, $v := .Runtimes}}{{$k}} {{end}}' 2>/dev/null | grep -qw nvidia; then
    export ULTRON_RUNTIME=nvidia
else
    export ULTRON_RUNTIME=runc
    echo "note: no nvidia container runtime: the detector runs on the CPU (slow)" >&2
fi
LOGS="$ULTRON_RUNS_DIR/robot/logs"

running() { [[ "$(docker inspect -f '{{.State.Running}}' ultron 2>/dev/null)" == true ]]; }
inside() { docker exec ultron bash -c "source /opt/ros/humble/setup.bash && source /opt/explore_ws/install/setup.bash && source /opt/unitree_ros2/install/setup.bash && $1"; }

jetson_defaults() {  # JetPack 6 L4T image (CUDA 12.6, cuDNN 9) and NVIDIA's torch for it; each overridable
    export ULTRON_BASE=${ULTRON_BASE:-nvcr.io/nvidia/l4t-jetpack:r36.4.0}
    export ULTRON_TORCH_INDEX=${ULTRON_TORCH_INDEX:-https://pypi.jetson-ai-lab.io/jp6/cu126}
    export ULTRON_TORCH_PACKAGES=${ULTRON_TORCH_PACKAGES:-torch==2.11.0 torchvision==0.26.0}
}
need_disk() {  # fail now, not 30 minutes into the build
    local free_gb
    free_gb=$(df -BG --output=avail "$(docker info -f '{{.DockerRootDir}}' 2>/dev/null || echo /)" | tail -1 | tr -dc 0-9)
    if (( free_gb < $1 )); then
        echo "Only ${free_gb} GB free for Docker; this build needs about $1 GB (the L4T base alone is ~12 GB)." >&2; exit 2
    fi
}

case ${1:-} in
    build)
        if [[ $(uname -m) == aarch64 ]]; then
            jetson_defaults
            l4t=$(head -1 /etc/nv_tegra_release 2>/dev/null || true)
            if [[ $ULTRON_BASE == *l4t-jetpack:r36* && $l4t != *"R36"* ]]; then
                echo "This Jetson runs '${l4t:-no /etc/nv_tegra_release}', the image is for JetPack 6 (L4T R36)." >&2
                echo "Flash JetPack 6, or set ULTRON_BASE / ULTRON_TORCH_INDEX for this JetPack." >&2; exit 2
            fi
            need_disk 30
        fi
        "${COMPOSE[@]}" build
        echo "Built. On the robot run: scripts/robot.sh check   (with the GPU)" ;;
    build-jetson)
        # On an x86 PC: build the Jetson (arm64) image under QEMU emulation (slow: hours), save it to a file for the
        # Jetson. The same Dockerfile and checks as a build on the Jetson; only the GPU check waits for the Jetson.
        [[ $(uname -m) == x86_64 ]] || { echo "build-jetson is for an x86 PC; on the Jetson use: build" >&2; exit 2; }
        if ! grep -qs enabled /proc/sys/fs/binfmt_misc/qemu-aarch64; then
            echo "No arm64 emulation. Install it once (registers QEMU with the kernel until reboot):" >&2
            echo "  docker run --privileged --rm tonistiigi/binfmt --install arm64" >&2; exit 2
        fi
        jetson_defaults; need_disk 40
        out=${2:-$ULTRON_RUNS_DIR/ultron-robot-jetson.tar.gz}
        docker buildx build --platform linux/arm64 --load -t ultron-robot:humble-arm64 \
            -f "$REPO/docker-deploy/Dockerfile" --build-arg BASE="$ULTRON_BASE" \
            --build-arg TORCH_INDEX="$ULTRON_TORCH_INDEX" --build-arg TORCH_PACKAGES="$ULTRON_TORCH_PACKAGES" "$REPO"
        docker save ultron-robot:humble-arm64 | gzip -1 > "$out"
        echo "Saved $out ($(du -h "$out" | cut -f1)). On the Jetson, in the repo:"
        echo "  gunzip -c ultron-robot-jetson.tar.gz | docker load && docker tag ultron-robot:humble-arm64 ultron-robot:humble"
        echo "  scripts/robot.sh check" ;;
    check)
        # the image check again, now with the GPU and the mounted repo: pass/fail
        exec docker run --rm --runtime "$ULTRON_RUNTIME" --network none -e NVIDIA_VISIBLE_DEVICES=all \
            -e NVIDIA_DRIVER_CAPABILITIES=all -v "$REPO":/ultron:ro --entrypoint bash \
            "${ULTRON_IMAGE:-ultron-robot:humble}" /check_image.sh --gpu ;;
    up)
        mode=${2:-manual}
        case $mode in manual|map|auto) ;; *) echo "mode: manual | map | auto" >&2; exit 2 ;; esac
        [[ -n ${OPENAI_API_KEY:-}${OPENAI_BASE_URL:-} ]] || \
            echo "warning: OPENAI_API_KEY is not set: the pipeline will not start (export it, then up again)" >&2
        if running; then "${COMPOSE[@]}" down --timeout 15 >/dev/null 2>&1 || true; fi
        ULTRON_MODE=$mode "${COMPOSE[@]}" up -d
        echo "ULTRON up in $mode mode. Dashboard: http://$(hostname -I 2>/dev/null | awk '{print $1}'):${DASHBOARD_PORT:-8000}"
        echo "Logs: scripts/robot.sh logs [NAME]   Status: scripts/robot.sh status   Stop: scripts/robot.sh down"
        sleep 3; tail -n 20 "$LOGS/launch.log" 2>/dev/null || true ;;
    down)
        "${COMPOSE[@]}" down --timeout 20 ;;
    status)
        if ! running; then echo "not running (scripts/robot.sh up [MODE])"; exit 1; fi
        echo "== processes"; inside "ps -eo pid,etime,args --sort=start_time | grep -E 'ultron|ros2|_node|slam|explore|controller|planner|bt_nav|relay|lidar_odom' | grep -v grep | cut -c1-150"
        echo "== robot topics (rate over 3 s)"
        for topic in ${CLOUD_TOPIC:-/scan_cloud} /camera_depth/head/color/image_raw /camera_depth/head/depth/image_rect_raw /odom /map /cmd_vel; do
            rate=$(inside "timeout 4 ros2 topic hz $topic --window 20 2>/dev/null | grep -m1 'average rate' | awk '{print \$3}'" || true)
            [[ -n $rate ]] && rate="$rate Hz" || rate="no messages"
            printf '  %-45s %s\n' "$topic" "$rate"
        done
        echo "== dashboard"; curl -fs -m 3 "http://127.0.0.1:${DASHBOARD_PORT:-8000}/api/live" >/dev/null && echo "  answers on :${DASHBOARD_PORT:-8000}" || echo "  not answering"
        echo "== last launcher lines"; tail -n 5 "$LOGS/launch.log" 2>/dev/null ;;
    logs)
        name=${2:-}
        if [[ -z $name || $name == -f ]]; then
            ls "$LOGS" | sed 's/\.log$//' | tr '\n' ' '; echo; tail -n 30 "$LOGS/launch.log"; exit 0
        fi
        [[ ${3:-} == -f ]] && exec tail -n 50 -f "$LOGS/$name.log"
        tail -n 80 "$LOGS/$name.log" ;;
    shell)
        exec docker exec -it ultron /entrypoint.sh shell ;;
    play)
        bag=$(realpath "${2:?play BAG [RATE]}"); rate=${3:-1.0}
        running || { echo "start the stack first: scripts/robot.sh up [MODE]" >&2; exit 2; }
        # the topics the stack uses (the robot's own message types, e.g. rslidar packets, need not exist here)
        exec docker run --rm --network host --ipc host --user "$ULTRON_UID:$ULTRON_GID" -e HOME=/tmp -e USER=ultron \
            -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} -e RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp} \
            -e ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0} -e FASTRTPS_DEFAULT_PROFILES_FILE=/ultron/docker-deploy/fastdds.xml -v "$bag":/bag:ro -v "$REPO":/ultron:ro \
            --entrypoint bash "${ULTRON_IMAGE:-ultron-robot:humble}" -c \
            "source /opt/ros/humble/setup.bash && ros2 bag play /bag --clock 50 --rate $rate --topics ${CLOUD_TOPIC:-/scan_cloud} \
             /camera_depth/head/color/image_raw /camera_depth/head/color/camera_info /camera_depth/head/depth/image_rect_raw \
             /camera_depth/head/depth/camera_info /imu/data /tf /tf_static" ;;
    *)
        sed -n 2,22p "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
