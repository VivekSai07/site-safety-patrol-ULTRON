#!/usr/bin/env bash
# Everything needed to build the all-in-one robot container, collected on the B2's computer into one
# text file. Read-only: installs nothing, uses no sudo, starts no driver, publishes no topic and sends
# no command. Takes about 1-2 minutes.
#
#   bash scripts/robot_facts.sh            -> ~/ultron-facts-<time>.txt (and a short summary at the end)
#
# Send the file back, e.g. from the laptop: scp icom@192.168.123.222:'~/ultron-facts-*.txt' .
# Works from any folder and without the rest of the repo (copy just this file if needed).
# no `set -e`/`-u`: every probe may fail, and ROS setup files read unset variables
OUT="$HOME/ultron-facts-$(date +%Y%m%d-%H%M%S).txt"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." 2>/dev/null && pwd)"
[ -f "$REPO/scripts/b2_check.py" ] || REPO="$HOME/ultron"   # pasted into ~ rather than run from the repo
T() { timeout "$@"; }   # every probe is time-bounded: a hung ROS call must not hang the script

section() { echo; echo "===== $*"; }
have() { command -v "$1" >/dev/null 2>&1; }

ros_env() {
    if [ -z "${ROS_DISTRO:-}" ]; then
        for d in humble jazzy iron foxy; do
            [ -f "/opt/ros/$d/setup.bash" ] && { source "/opt/ros/$d/setup.bash"; break; }
        done
    fi
    for f in ${ULTRON_ROS_SETUP:-}; do [ -f "$f" ] && source "$f"; done
    # workspaces that may hold the drivers (rslidar, xsens, realsense, unitree)
    for f in $(find "$HOME" -maxdepth 4 -path '*/install/setup.bash' 2>/dev/null | head -10); do
        echo "(sourcing $f)"; source "$f" 2>/dev/null
    done
}

collect() {
    section "1. machine"
    date; hostname; uname -a; uptime
    cat /etc/os-release 2>/dev/null | grep -E '^(NAME|VERSION)='
    echo "arch: $(uname -m)   cpus: $(nproc)"
    free -h
    df -h / "$HOME" /var/lib/docker 2>/dev/null
    id

    section "2. Jetson / NVIDIA"
    cat /etc/nv_tegra_release 2>/dev/null || echo "(no /etc/nv_tegra_release: not a Jetson?)"
    cat /proc/device-tree/model 2>/dev/null; echo
    dpkg -l 2>/dev/null | grep -E 'nvidia-jetpack |nvidia-l4t-core|nvidia-l4t-cuda |cuda-toolkit|libcudnn[0-9] |tensorrt |nvidia-container' \
        | awk '{print $2, $3}'
    ls -d /usr/local/cuda* 2>/dev/null; cat /usr/local/cuda/version.* 2>/dev/null | head -5
    have nvcc && nvcc --version | tail -2
    have nvpmodel && T 5 nvpmodel -q 2>/dev/null
    have tegrastats && T 3 tegrastats --interval 1000 2>/dev/null | head -1
    have nvidia-smi && T 10 nvidia-smi 2>/dev/null | head -15

    section "3. Python"
    python3 --version
    python3 -m pip --version 2>/dev/null
    python3 -m pip list 2>/dev/null | grep -iE '^(torch|torchvision|ultralytics|numpy|opencv|pillow|unitree|cyclonedds|rclpy|kiss|fastapi|uvicorn|pydantic|lap|clip) ' \
        || echo "(pip list unavailable)"
    T 60 python3 - <<'EOF' 2>&1
try:
    import torch
    print("torch", torch.__version__, "cuda available:", torch.cuda.is_available(),
          "device:", torch.cuda.get_device_name(0) if torch.cuda.is_available() else None)
except Exception as e:
    print("torch: not usable:", type(e).__name__, e)
for name in ("ultralytics", "cv2", "unitree_sdk2py", "cyclonedds", "rclpy", "kiss_icp", "PIL"):
    try:
        m = __import__(name)
        print(name, getattr(m, "__version__", "ok"))
    except Exception as e:
        print(name, "missing:", type(e).__name__)
EOF

    section "4. Docker"
    if have docker; then
        docker --version
        T 20 docker info 2>&1 | grep -iE 'server version|runtimes|default runtime|storage driver|docker root dir|cgroup|permission denied|cannot connect'
        cat /etc/docker/daemon.json 2>/dev/null
        have nvidia-container-cli && nvidia-container-cli --version 2>/dev/null | head -2
        have docker-compose && docker-compose --version
        T 10 docker compose version 2>/dev/null
        T 10 docker images --format '{{.Repository}}:{{.Tag}}  {{.Size}}' 2>/dev/null | head -20
        T 10 docker ps -a --format '{{.Names}}  {{.Image}}  {{.Status}}' 2>/dev/null | head -20
    else
        echo "(docker not installed)"
    fi
    groups | grep -qw docker && echo "user is in group docker" || echo "user NOT in group docker (docker needs sudo)"

    section "5. network and internet"
    ip -4 -br addr 2>/dev/null || hostname -I
    ip route 2>/dev/null
    grep -E '^nameserver' /etc/resolv.conf 2>/dev/null
    for url in https://api.openai.com/v1/models https://pypi.org/simple/ https://github.com https://registry-1.docker.io/v2/ \
               https://nvcr.io/v2/ https://pypi.jetson-ai-lab.io/ https://pypi.jetson-ai-lab.dev/ http://packages.ros.org/ros2/ubuntu/; do
        code=$(T 8 curl -s -o /dev/null -w '%{http_code}' "$url" 2>/dev/null)
        echo "$url -> ${code:-no answer}"
    done
    for host in 192.168.123.161 192.168.123.18 192.168.1.200; do   # B2 motion board, other robot hosts, RoboSense default
        T 2 ping -c1 -W1 $host >/dev/null 2>&1 && echo "$host answers" || echo "$host no answer"
    done

    section "6. time (stamps across machines must agree)"
    date +%s.%N
    have timedatectl && timedatectl 2>/dev/null | grep -E 'synchronized|NTP|Time zone'
    have chronyc && T 5 chronyc tracking 2>/dev/null | head -4

    section "7. ROS"
    ros_env
    echo "ROS_DISTRO=${ROS_DISTRO:-none}"
    env | grep -E '^(ROS_|RMW_|CYCLONEDDS|FASTRTPS)' | sed 's/^/  /'
    ls /opt/ros 2>/dev/null
    have ros2 || { echo "(no ros2 command)"; return; }
    T 30 ros2 pkg list 2>/dev/null | grep -E 'nav2_bringup|slam_toolbox|pointcloud_to_laserscan|explore|rslidar|realsense|xsens|unitree|cyclonedds|fastrtps|foxglove' \
        | sed 's/^/  pkg /'
    echo "-- topics (with types)"
    T 25 ros2 topic list -t --no-daemon 2>&1 | head -120
    echo "-- the same with CycloneDDS (Unitree's state topics often only show there)"
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp T 25 ros2 topic list -t --no-daemon 2>&1 | head -60
    echo "-- nodes"
    T 20 ros2 node list --no-daemon 2>&1 | head -60

    section "8. sensor samples (one message each, 8 s max)"
    for topic in /scan_cloud /rslidar_points /camera_depth/head/color/camera_info /camera_depth/head/depth/camera_info /imu/data; do
        echo "-- $topic header"
        T 8 ros2 topic echo --once --no-arr "$topic" 2>&1 | head -20
    done
    echo "-- /tf_static"
    T 8 ros2 topic echo --once --no-arr /tf_static 2>&1 | grep -E 'frame_id|child_frame_id|x:|y:|z:|w:' | head -60
    echo "-- /tf frames seen in 3 s"
    T 4 ros2 topic echo --no-arr /tf 2>/dev/null | grep -E 'frame_id' | sort | uniq -c | head -20
    for topic in /odom /sportmodestate /lf/sportmodestate /wirelesscontroller /lowstate /lf/lowstate /cmd_vel /map; do
        echo "-- $topic (one message, if published)"
        T 6 ros2 topic echo --once --no-arr "$topic" 2>&1 | head -25
    done

    section "9. rates (5 s each)"
    for topic in /scan_cloud /camera_depth/head/color/image_raw /camera_depth/head/depth/image_rect_raw /imu/data; do
        echo "-- $topic"
        T 7 ros2 topic hz "$topic" 2>&1 | tail -3
    done

    section "10. drivers and services"
    ps aux | grep -iE 'realsense|rslidar|xsens|unitree|ros2|launch|_node|ollama|docker' | grep -v grep | cut -c1-200 | head -40
    systemctl list-units --type=service --no-pager 2>/dev/null | grep -iE 'ros|lidar|xsens|realsense|unitree|camera|docker|ollama'
    lsusb 2>/dev/null | head -20
    ls -l /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null | head -20
    echo "-- shell history: how drivers were started before"
    grep -hE 'ros2 (launch|run)|rslidar|xsens|realsense|RMW_IMPLEMENTATION|CYCLONEDDS|ROS_DOMAIN_ID|docker (run|compose)' \
        "$HOME/.bash_history" "$HOME/.zsh_history" 2>/dev/null | tail -40
    echo "-- .bashrc ROS lines"; grep -nE 'ros|ROS_|RMW|CYCLONE|unitree|source' "$HOME/.bashrc" 2>/dev/null

    section "11. Unitree SDK on this machine"
    find / -maxdepth 4 -type d \( -name 'unitree_sdk2*' -o -name 'unitree_ros2' \) 2>/dev/null | head -10
    ls /opt/unitree* 2>/dev/null | head

    if [ -n "$REPO" ] && [ -x "$REPO/scripts/b2_check.py" -o -f "$REPO/scripts/b2_check.py" ]; then
        section "12. ULTRON sensor preflight (scripts/b2_check.py)"
        (cd "$REPO" && git log -1 --oneline 2>/dev/null)
        T 40 python3 "$REPO/scripts/b2_check.py" --seconds 3 2>&1 | tail -40
    fi
}

echo "Collecting into $OUT (about 1-2 minutes) ..."
collect > "$OUT" 2>&1

summary() {
    echo
    echo "================ summary ================"
    grep -m1 -E '^# R[0-9]+' "$OUT" | sed 's/^/L4T: /' || echo "L4T: unknown"
    grep -m1 -E '^nvidia-jetpack ' "$OUT" | sed 's/^/JetPack: /'
    grep -m1 -E '^arch:' "$OUT"
    grep -m1 -E '^torch ' "$OUT" || grep -m1 'torch: not usable' "$OUT"
    grep -m1 -E '^Docker version' "$OUT" || echo "docker: not installed"
    grep -m1 -iE 'runtimes:' "$OUT"
    grep -m1 -E 'group docker' "$OUT"
    grep -E 'api.openai.com|pypi.org|registry-1.docker.io' "$OUT" | head -3
    echo "(internet: 200/401/403 = reachable; 'no answer' or 000 = blocked)"
    grep -m1 -E '^ROS_DISTRO=' "$OUT"
    df -h / | tail -1 | awk '{print "disk /: " $4 " free of " $2}'
    echo "full report: $OUT"
    echo "copy it back:  scp $(whoami)@$(hostname -I 2>/dev/null | awk '{print $1}'):$OUT ."
}
summary | tee -a "$OUT"
