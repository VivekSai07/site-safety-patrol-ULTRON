#!/usr/bin/env bash
# The whole ULTRON stack on the robot, in one container (docker/robot/). Run on the B2's computer, in the repo.
#
#   scripts/robot.sh build               build the image (once, and after a Dockerfile change; git pull needs none)
#   scripts/robot.sh up [MODE]           start: manual (default) | map | nav | auto  (see below)
#   scripts/robot.sh savemap NAME        save the running SLAM map to runs/maps/NAME (map and auto)
#   scripts/robot.sh motion enable|disable   ask the running motion bridge to accept / ignore /cmd_vel
#   scripts/robot.sh down                stop everything
#   scripts/robot.sh status              what runs, and whether the robot's topics arrive
#   scripts/robot.sh logs [NAME] [-f]    a process's log (dashboard bridge odometry nav pipeline relay motion);
#                                        without NAME: the launcher's log and the list
#   scripts/robot.sh shell               a shell inside the container (ROS sourced)
#   scripts/robot.sh play BAG [RATE]     test without the robot: play a recorded bag into the running stack
#                                        (for map/auto start the stack with ULTRON_SIM_TIME=1: the bag's clock)
#
# Modes:
#   manual  dashboard, camera relay, pipeline. The operator drives by remote; the dashboard shows objects,
#           ladder sheets and what to look at next.
#   map     manual + lidar odometry + SLAM: a live map and the robot's pose on the dashboard.
#   nav     a saved map (ULTRON_MAP, localisation) + Nav2: goals on the dashboard. Motion as in auto.
#   auto    map + Nav2 + explore_lite: Let it look around on the dashboard. The robot moves only with
#           ULTRON_MOTION=1 (the motion bridge); the remote controller always takes over.
#
# Environment: OPENAI_API_KEY (needed for the pipeline), ROS_DOMAIN_ID / RMW_IMPLEMENTATION (as the robot's
# drivers), DASHBOARD_PORT (8000), MISSION, SITE, ULTRON_MOTION, ULTRON_BASE (build: the Jetson's L4T image).
# Details: docs/ROBOT_CONTAINER.md
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE=(docker compose -f "$REPO/docker/robot/compose.yaml")
export ULTRON_UID=$(id -u) ULTRON_GID=$(id -g)
# The OpenAI key: an exported OPENAI_API_KEY wins, else the line OPENAI_API_KEY=sk-... in the repo's .env (git-ignored,
# chmod 600). Read as data, never sourced. It reaches the container when it starts, never the image. Without a key
# the pipeline runs in its free mode (scripts/robot/launch.sh).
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
inside() { docker exec ultron bash -c "source /opt/ros/humble/setup.bash && source /opt/explore_ws/install/setup.bash && $1"; }

case ${1:-} in
    build)
        if [[ $(uname -m) == aarch64 && -z ${ULTRON_BASE:-} ]]; then
            echo "On the Jetson set ULTRON_BASE to an L4T image with CUDA (docs/ROBOT_CONTAINER.md), and" >&2
            echo "ULTRON_TORCH_INDEX to NVIDIA's Jetson wheels (or none if the base has torch)." >&2
            exit 2
        fi
        "${COMPOSE[@]}" build ;;
    up)
        mode=${2:-manual}
        case $mode in manual|map|nav|auto) ;; *) echo "mode: manual | map | nav | auto" >&2; exit 2 ;; esac
        [[ -n ${OPENAI_API_KEY:-}${OPENAI_BASE_URL:-} ]] || \
            echo "note: no OPENAI_API_KEY (.env): the pipeline runs in free mode (detector only, template answers)" >&2
        if running; then "${COMPOSE[@]}" down --timeout 15 >/dev/null 2>&1 || true; fi
        ULTRON_MODE=$mode "${COMPOSE[@]}" up -d
        echo "ULTRON up in $mode mode. Dashboard: http://$(hostname -I 2>/dev/null | awk '{print $1}'):${DASHBOARD_PORT:-8000}"
        echo "Logs: scripts/robot.sh logs [NAME]   Status: scripts/robot.sh status   Stop: scripts/robot.sh down"
        sleep 3; tail -n 20 "$LOGS/launch.log" 2>/dev/null || true ;;
    down)
        "${COMPOSE[@]}" down --timeout 20 ;;
    savemap)
        name=${2:?savemap NAME}
        [[ $name =~ ^[A-Za-z0-9._-]+$ && $name != latest ]] || { echo "NAME: letters, digits, . _ -" >&2; exit 2; }
        running || { echo "not running (scripts/robot.sh up map)" >&2; exit 1; }
        host="$ULTRON_RUNS_DIR/maps/$name"; guest="/ultron/runs/maps/$name/map"
        [[ -e $host ]] && { echo "$host exists; choose another name" >&2; exit 2; }
        mkdir -p "$host"
        inside "timeout 60 ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \"{name: {data: '$guest'}}\"" >/dev/null
        inside "timeout 60 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \"{filename: '$guest'}\"" >/dev/null
        for f in map.pgm map.yaml map.posegraph map.data; do
            [[ -s $host/$f ]] || { echo "saving failed: $host/$f missing (is SLAM mapping? scripts/robot.sh logs nav)" >&2; exit 1; }
        done
        # map_saver writes free_thresh 0.25, which makes unknown cells (205) load as FREE; 0.196 keeps them unknown
        sed -i 's/^free_thresh: 0\.25$/free_thresh: 0.196/' "$host/map.yaml"
        ln -sfn "$name" "$ULTRON_RUNS_DIR/maps/latest"
        echo "Map saved: $host  (runs/maps/latest points to it)" ;;
    motion)
        case ${2:-} in enable) value=true ;; disable) value=false ;; *) echo "motion enable | disable" >&2; exit 2 ;; esac
        running || { echo "not running" >&2; exit 1; }
        inside "ps -eo args | grep -q '[b]2_motion_bridge.py'" ||
            { echo "no motion bridge in this session (started without --motion / ULTRON_MOTION=1)" >&2; exit 1; }
        inside "timeout 10 ros2 topic pub --once /ultron/motion/enable std_msgs/msg/Bool '{data: $value}'" >/dev/null
        echo "sent motion $2; state:"
        inside "timeout 5 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /ultron/motion/state std_msgs/msg/String" || true ;;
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
            -e ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0} -e FASTRTPS_DEFAULT_PROFILES_FILE=/ultron/docker/robot/fastdds.xml -v "$bag":/bag:ro -v "$REPO":/ultron:ro \
            --entrypoint bash "${ULTRON_IMAGE:-ultron-robot:humble}" -c \
            "source /opt/ros/humble/setup.bash && ros2 bag play /bag --clock 50 --rate $rate --topics ${CLOUD_TOPIC:-/scan_cloud} \
             /camera_depth/head/color/image_raw /camera_depth/head/color/camera_info /camera_depth/head/depth/image_rect_raw \
             /camera_depth/head/depth/camera_info /imu/data /tf /tf_static" ;;
    *)
        sed -n 2,22p "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
