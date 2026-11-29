#!/usr/bin/env bash
# Robot side of scripts/robot: runs on the B2's computer, inside the folder scripts/robot synced
# (ROOT/app/deploy/robot). Not meant to be started by hand, but safe to.
#
#   remote.sh up [--cpu|--gpu] [--rebuild]   settings (NAME=value lines, the OpenAI key among them) on
#                                      stdin; build images if their inputs changed, start the containers
#   remote.sh down                     stop and remove our containers
#   remote.sh finish                   end the survey: stop the relay, the pipeline inspects and exits
#   remote.sh status                   containers, GPU use by the pipeline, last log lines
#   remote.sh brief                    machine-readable state (name=value lines)
#   remote.sh logs [compose options]   e.g. logs -f pipeline
#   remote.sh check                    sensor table from inside the relay container, per DDS setting
#   remote.sh survey                   read-only report of the machine: memory, containers, processes
#   remote.sh kill [--force] PID...    SIGTERM host processes (refuses drivers and system services)
#   remote.sh stop-container NAME...   docker stop other containers (not removed: docker start undoes it)
#
# It touches only: its own folder ROOT, docker objects named ultron*, and what `kill` /
# `stop-container` are told to. It never edits .bashrc, installs host packages or starts a driver.
# The OpenAI key is never written to disk here: it arrives on stdin, lives in this process and in
# the pipeline container's environment, and is gone with `down`.
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR="$(cd "$HERE/../.." && pwd)"
ROOT="$(dirname "$APP_DIR")"
DATA_DIR="$ROOT/data"
STATE="$ROOT/state"
RUN_ENV="$STATE/run.env"   # the last start's settings, without the key: what status, logs, finish need

say()  { printf '%s\n' "$*"; }
step() { printf '\n== %s\n' "$*"; }
die()  { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

# Several people (and Claude Code) drive this at once. Who did what, for the others to see:
journal() { mkdir -p "$STATE"; printf '%s %s: %s\n' "$(date '+%H:%M:%S')" "${ULTRON_ACTOR:-someone}" "$*" >> "$STATE/journal.log"; }

lock() {  # lock ACTION: one start / stop / finish at a time; a lock whose process is gone is taken over
    mkdir -p "$STATE"
    if ! mkdir "$STATE/lock" 2>/dev/null; then
        local pid
        pid=$(cat "$STATE/lock/pid" 2>/dev/null || true)
        if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
            die "busy: $(cat "$STATE/lock/who" 2>/dev/null). Try again when that is done."
        fi
        rm -rf "$STATE/lock"; mkdir "$STATE/lock"
    fi
    echo $$ > "$STATE/lock/pid"
    echo "${ULTRON_ACTOR:-someone} is running '$1' since $(date '+%H:%M:%S')" > "$STATE/lock/who"
    trap 'rm -rf "$STATE/lock"' EXIT
    journal "$1"
}

# Settings a start may carry. Anything else on stdin is ignored.
ALLOWED=' OPENAI_API_KEY OPENAI_BASE_URL ULTRON_VLM_MODEL ULTRON_TRIAGE_MODEL ULTRON_VLM_REASONING ULTRON_TRIAGE_REASONING ULTRON_TRIAGE_DETAIL ULTRON_DETECTOR_IMGSZ DASH_PORT RELAY_PORT ULTRON_MODE ULTRON_DETECTOR ULTRON_SITE ULTRON_MISSION ROS_DOMAIN_ID ULTRON_DDS PIPELINE_ARGS RELAY_ARGS APP_BASE_IMAGE APP_RUNTIME VARIANT '
SECRET=' OPENAI_API_KEY '

read_settings() {  # read_settings FILE|-: NAME=value lines, read as data and exported
    local line name value
    while IFS= read -r line || [ -n "$line" ]; do
        case "$line" in ''|'#'*) continue ;; esac
        name="${line%%=*}"; value="${line#*=}"
        case "$ALLOWED" in *" $name "*) ;; *) continue ;; esac
        case "$value" in \"*\"|\'*\') value="${value:1:${#value}-2}" ;; esac
        if [ -n "$value" ]; then export "$name=$value"; fi
    done < "${1/#-//dev/stdin}"
}

sha() { if command -v sha256sum >/dev/null; then sha256sum; else shasum -a 256; fi | cut -c1-16; }

settings() {  # every variable compose.yaml interpolates
    mkdir -p "$STATE" "$DATA_DIR/home"
    VARIANT="${VARIANT:-gpu}"
    case "$VARIANT" in
        gpu) APP_BASE_IMAGE="${APP_BASE_IMAGE:-ultralytics/ultralytics:8.4.220-jetson-jetpack6}"; APP_TORCH_SOURCE=base; APP_RUNTIME="${APP_RUNTIME:-nvidia}" ;;
        cpu) APP_BASE_IMAGE=ubuntu:22.04; APP_TORCH_SOURCE=pypi; APP_RUNTIME=runc ;;
        *) die "unknown variant $VARIANT" ;;
    esac
    APP_IMAGE="ultron-app:$VARIANT"; RELAY_IMAGE="ultron-relay:humble"
    APP_INPUTS="$(cat "$HERE/Dockerfile.app" "$HERE/requirements.py" "$APP_DIR/pyproject.toml" | sha)-$(printf '%s' "$APP_BASE_IMAGE" | sha)"
    RELAY_INPUTS="$(sha < "$HERE/Dockerfile.relay")"
    DASH_PORT="${DASH_PORT:-8010}"; RELAY_PORT="${RELAY_PORT:-5600}"
    ULTRON_MODE="${ULTRON_MODE:-patrol}"; ULTRON_DETECTOR="${ULTRON_DETECTOR:-yolo}"
    ULTRON_SITE="${ULTRON_SITE:-hall}"; ULTRON_MISSION="${ULTRON_MISSION:-none}"
    ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"; ULTRON_DDS="${ULTRON_DDS:-}"
    PIPELINE_ARGS="${PIPELINE_ARGS:-}"; RELAY_ARGS="${RELAY_ARGS:-}"
    HOST_UID="$(id -u)"; HOST_GID="$(id -g)"
    export APP_DIR DATA_DIR APP_BASE_IMAGE APP_TORCH_SOURCE APP_RUNTIME APP_IMAGE RELAY_IMAGE \
        APP_INPUTS RELAY_INPUTS DASH_PORT RELAY_PORT ULTRON_MODE ULTRON_DETECTOR ULTRON_SITE ULTRON_MISSION \
        ROS_DOMAIN_ID ULTRON_DDS PIPELINE_ARGS RELAY_ARGS HOST_UID HOST_GID
    case "$ULTRON_MODE" in patrol|online) ;; *) die "ULTRON_MODE must be patrol or online, not '$ULTRON_MODE'" ;; esac
    case "$ULTRON_DETECTOR" in yolo|yolo:*|vlm) ;; *) die "ULTRON_DETECTOR must be yolo or vlm, not '$ULTRON_DETECTOR'" ;; esac
}

last_run() {  # the settings of the last start, for commands that act on what is running
    if [ -f "$RUN_ENV" ]; then read_settings "$RUN_ENV"; fi
    settings
}

save_run() {
    local name
    ( umask 077
      for name in $ALLOWED; do
          case "$SECRET" in *" $name "*) continue ;; esac
          if [ -n "${!name:-}" ]; then printf '%s=%s\n' "$name" "${!name}"; fi
      done > "$RUN_ENV" )
}

compose() { docker compose -p ultron -f "$HERE/compose.yaml" "$@"; }

image_inputs() { docker image inspect -f '{{ index .Config.Labels "ultron.inputs" }}' "$1" 2>/dev/null || true; }

port_free() {  # port_free HOST PORT
    python3 -c 'import socket, sys
s = socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
try: s.bind((sys.argv[1], int(sys.argv[2])))
except OSError: sys.exit(1)' "$1" "$2"
}

pick_port() {  # pick_port HOST WANTED NAME: the wanted port, or the next free one of the 20 above it
    local port="$2" last=$(( $2 + 20 ))
    while [ "$port" -le "$last" ]; do
        if port_free "$1" "$port"; then
            if [ "$port" != "$2" ]; then
                say "port $2 ($3) is taken on the robot, using $port instead. Held by:" >&2
                (ss -Hltnp 2>/dev/null | grep -E "[:.]$2[[:space:]]" | awk '{print "    " $4, $6}' >&2) || true
            fi
            printf '%s' "$port"; return 0
        fi
        port=$((port + 1))
    done
    die "no free port for the $3 between $2 and $last on the robot (scripts/robot survey)"
}

preflight() {
    step "Preflight"
    command -v docker >/dev/null || die "docker is not installed on the robot"
    docker info >/dev/null 2>&1 || die "docker does not answer (is $(id -un) in the docker group, is the daemon up?)"
    docker compose version >/dev/null 2>&1 || die "docker compose (v2) is missing"
    if [ "$APP_RUNTIME" = nvidia ]; then
        docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"' \
            || die "docker has no nvidia runtime; use: scripts/robot up --cpu"
    fi
    [ -n "${OPENAI_API_KEY:-}" ] || die "no OPENAI_API_KEY arrived (set it in deploy/robot/robot.env on the laptop)"
    local free_gb images
    images=$(docker info --format '{{.DockerRootDir}}' 2>/dev/null); [ -d "$images" ] || images="$ROOT"
    free_gb=$(df -Pk "$images" | awk 'NR==2 {print int($4/1048576)}')
    say "disk: ${free_gb} GB free where docker keeps images ($images)"
    if [ -z "$(image_inputs "$APP_IMAGE")" ] && [ "$VARIANT" = gpu ] && [ "$free_gb" -lt 35 ]; then
        die "the first GPU build needs about 35 GB free (7.7 GB download, 23 GB unpacked); ${free_gb} GB left (docker system df shows what holds it)"
    fi
    if command -v free >/dev/null; then free -h | awk 'NR==2 {print "memory: " $7 " available of " $2}'; fi
    local others
    others=$(docker ps --format '{{.Names}} ({{.Image}})' | grep -v '^ultron-' || true)
    if [ -n "$others" ]; then
        say "other containers running (left alone; scripts/robot survey shows what they use):"
        printf '%s\n' "$others" | sed 's/^/    /'
    fi
}

build() {  # build IMAGE INPUTS SERVICE: detached, so a dropped SSH session does not cancel it
    local image="$1" inputs="$2" service="$3" log="$STATE/build-$3.log" rc="$STATE/build-$3.rc" pidf="$STATE/build-$3.pid" pid
    if [ "${REBUILD:-0}" != 1 ] && [ "$(image_inputs "$image")" = "$inputs" ]; then
        say "$image is up to date"
        return 0
    fi
    pid=$(cat "$pidf" 2>/dev/null || true)
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        say "A build of $image is already running (pid $pid); following it."
    else
        step "Building $image (the first GPU build pulls a 7.7 GB base image: 10-25 minutes)"
        rm -f "$rc"; : > "$log"
        # the build needs no key: keep it out of that long-lived process
        OPENAI_API_KEY='' nohup bash -c "docker compose -p ultron -f '$HERE/compose.yaml' --progress plain build $service; echo \$? > '$rc'" \
            >> "$log" 2>&1 < /dev/null &
        pid=$!; echo "$pid" > "$pidf"
    fi
    tail -n +1 -f "$log" &
    local tailer=$!
    while kill -0 "$pid" 2>/dev/null; do sleep 2; done
    sleep 1; kill "$tailer" 2>/dev/null || true; wait "$tailer" 2>/dev/null || true
    [ "$(cat "$rc" 2>/dev/null)" = 0 ] || die "building $image failed (log: $log)"
    say "$image built"
}

cmd_up() {
    while [ $# -gt 0 ]; do
        case "$1" in
            --cpu) flag_variant=cpu ;;
            --gpu) flag_variant=gpu ;;
            --rebuild) REBUILD=1 ;;
            *) die "up: unknown option $1" ;;
        esac
        shift
    done
    [ -t 0 ] && die "up reads its settings from stdin (scripts/robot sends them)"
    read_settings -
    lock "start ${ULTRON_MODE:-patrol}"
    [ -n "${flag_variant:-}" ] && VARIANT="$flag_variant"
    settings
    preflight
    step "Stopping our previous containers"
    compose down --remove-orphans --timeout 20 2>&1 | sed 's/^/    /' || true
    DASH_PORT=$(pick_port 127.0.0.1 "$DASH_PORT" dashboard)
    RELAY_PORT=$(pick_port 0.0.0.0 "$RELAY_PORT" relay)
    [ "$RELAY_PORT" = "$DASH_PORT" ] && RELAY_PORT=$(pick_port 0.0.0.0 $((DASH_PORT + 1)) relay)
    export DASH_PORT RELAY_PORT
    build "$APP_IMAGE" "$APP_INPUTS" dashboard
    build "$RELAY_IMAGE" "$RELAY_INPUTS" relay
    if [ "$ULTRON_MISSION" = none ]; then
        ULTRON_MISSION="HALL-$(date +%m%d-%H%M%S)"   # a new mission per start: the dashboard takes one verdict per mission
        export ULTRON_MISSION
        save_run; sed -i.bak '/^ULTRON_MISSION=/d' "$RUN_ENV" && rm -f "$RUN_ENV.bak"   # not pinned for the next start
        echo "$ULTRON_MISSION" > "$STATE/mission"
    else
        save_run; echo "$ULTRON_MISSION" > "$STATE/mission"
    fi
    step "Starting mission $ULTRON_MISSION (mode $ULTRON_MODE, detector $ULTRON_DETECTOR, $VARIANT image, dashboard port $DASH_PORT)"
    compose up -d --no-build --force-recreate 2>&1 | sed 's/^/    /'
    local i
    for i in $(seq 30); do
        port_free 127.0.0.1 "$DASH_PORT" || break
        sleep 1
    done
    port_free 127.0.0.1 "$DASH_PORT" && { compose logs --tail 30 dashboard; die "the dashboard did not come up"; }
    sleep 4
    show_status
}

running_mission() { cat "$STATE/mission" 2>/dev/null || echo none; }

show_status() {
    step "Containers (mission $(running_mission))"
    compose ps -a --format 'table {{.Service}}\t{{.State}}\t{{.Status}}' 2>/dev/null || compose ps -a || true
    local service
    for service in dashboard pipeline relay; do
        step "$service: last lines"
        compose logs --no-log-prefix --tail "${TAIL:-6}" "$service" 2>&1 | cut -c1-240 | sed 's/^/    /'
    done
    if [ -n "$(compose ps -q --status running pipeline 2>/dev/null)" ]; then
        step "Detector device"
        compose exec -T pipeline python3 -c 'import torch
ok = torch.cuda.is_available()
print("    torch", torch.__version__, "- CUDA:", torch.cuda.get_device_name(0) if ok else "NOT available (detector runs on the CPU)")' 2>&1 || true
    fi
}

cmd_brief() {  # name=value lines for the laptop's menu
    say "mission=$(running_mission)"
    say "mode=$ULTRON_MODE"; say "detector=$ULTRON_DETECTOR"; say "variant=$VARIANT"
    say "dash_port=$DASH_PORT"; say "relay_port=$RELAY_PORT"
    say "deployed=$(cat "$APP_DIR/DEPLOYED" 2>/dev/null || echo unknown)"
    local service state
    for service in dashboard pipeline relay; do
        state=$(compose ps -a --format '{{.State}}' "$service" 2>/dev/null | head -1)
        say "$service=${state:-absent}"
    done
    say "relay_line=$(compose logs --no-log-prefix --tail 1 relay 2>/dev/null | cut -c1-110)"
    say "journal=$(tail -1 "$STATE/journal.log" 2>/dev/null)"
    if [ -f "$STATE/lock/who" ]; then say "busy=$(cat "$STATE/lock/who")"; fi
}

cmd_survey() {
    step "Machine"; hostname; date; uptime
    step "Logged in"; who 2>/dev/null || true
    step "Memory (on a Jetson the GPU shares this RAM)"; free -h 2>/dev/null || true
    step "tegrastats (one sample)"; (timeout 3 tegrastats 2>/dev/null | head -1) || say "(no tegrastats)"
    step "nvidia-smi"; (timeout 10 nvidia-smi 2>&1 | head -30) || say "(no nvidia-smi)"
    step "Disk"; df -h / 2>/dev/null | tail -1; (timeout 20 docker system df 2>/dev/null) || true
    step "Containers (all)"
    docker ps -a --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}' 2>&1 || true
    step "Container memory and CPU (running)"
    (timeout 20 docker stats --no-stream --format 'table {{.Name}}\t{{.MemUsage}}\t{{.CPUPerc}}' 2>&1) || true
    step "Sensor drivers on the host (KEEP: the relay needs them)"
    pgrep -af "$DRIVERS" | cut -c1-200 || say "(none running: the relay will have no frames)"
    step "ULTRON processes outside our containers (left over from manual runs)"
    local pid found=0
    for pid in $(pgrep -f 'ultron\.(dashboard|pipeline|protocol)|ros_relay\.py|b2_motion_bridge|dashboard_bridge' || true); do
        grep -q docker "/proc/$pid/cgroup" 2>/dev/null && continue
        [ "$pid" = "$$" ] && continue
        ps -o pid=,etime=,rss=,args= -p "$pid" | cut -c1-200; found=1
    done
    [ "$found" = 1 ] || say "(none)"
    step "Top 15 by memory (PID, user, elapsed, %CPU, RSS, command)"
    ps -eo pid,user:10,etime,pcpu,rss,args --sort=-rss | awk 'NR>1 && NR<=16 {r=$5; $5=sprintf("%dMB", r/1024); print}' | cut -c1-200
    step "Top 15 by CPU"
    ps -eo pid,user:10,etime,pcpu,rss,args --sort=-pcpu | awk 'NR>1 && NR<=16 {r=$5; $5=sprintf("%dMB", r/1024); print}' | cut -c1-200
    step "ROS, Python and model-server processes (PID, elapsed, RSS, command)"
    ps -eo pid,etime,rss,args | grep -E 'ros2|_node|rviz|gazebo|gz |foxglove|python|ollama|jupyter|tritonserver|isaac' \
        | grep -vE "grep|remote\.sh|docker-compose|containerd" | awk '{r=$3; $3=sprintf("%dMB", r/1024); print}' | cut -c1-200 || true
    step "Listening TCP ports"; (ss -Hltnp 2>/dev/null | awk '{print $4, $6}' | sort -u | head -40) || true
}

# Processes `kill` refuses without --force: the sensor drivers the relay reads, anything that may be
# holding or moving the robot, and the machine's own services.
DRIVERS='realsense2_camera_node|rslidar_sdk_node|xsens_mti_node|overall_launch|livox|velodyne'
PROTECTED="$DRIVERS|unitree|sport|motion|cmd_vel|nav2|controller|teleop|joy|sshd|dockerd|containerd|systemd|gdm|Xorg|NetworkManager|wpa_supplicant"

cmd_kill() {
    local force=0 pid args failed=0
    [ "${1:-}" = --force ] && { force=1; shift; }
    [ $# -ge 1 ] || die "usage: kill [--force] PID..."
    for pid in "$@"; do
        case "$pid" in *[!0-9]*|'') die "not a PID: $pid" ;; esac
        args=$(ps -o args= -p "$pid" 2>/dev/null || true)
        [ -n "$args" ] || { say "$pid: no such process"; continue; }
        if [ "$pid" -le 2 ] || { [ "$force" = 0 ] && printf '%s' "$args" | grep -qE "$PROTECTED"; }; then
            say "$pid: REFUSED (driver, robot control or system service): ${args:0:120}"
            failed=1; continue
        fi
        kill -TERM "$pid" 2>/dev/null || { say "$pid: could not signal (other user?)"; failed=1; continue; }
        local i
        for i in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$pid" 2>/dev/null || break; sleep 0.5; done
        if kill -0 "$pid" 2>/dev/null; then
            if [ "$force" = 1 ]; then kill -KILL "$pid" 2>/dev/null || true; say "$pid: killed (SIGKILL): ${args:0:120}"
            else say "$pid: still running after SIGTERM (kill --force $pid sends SIGKILL): ${args:0:120}"; failed=1; fi
        else
            say "$pid: stopped: ${args:0:120}"
        fi
    done
    return $failed
}

cmd_stop_container() {
    [ $# -ge 1 ] || die "usage: stop-container NAME..."
    local name
    for name in "$@"; do
        docker stop --time 15 "$name" >/dev/null && say "$name: stopped (docker start $name brings it back)"
    done
}

command="${1:-}"; [ $# -gt 0 ] && shift
case "$command" in
    up)      cmd_up "$@" ;;
    down)    last_run; lock stop; compose down --remove-orphans --timeout 20; rm -f "$STATE/mission" ;;
    finish)  last_run; lock "finish survey"; compose stop --timeout 10 relay; say "Relay stopped: the pipeline now inspects what it found, then exits (scripts/robot logs pipeline)." ;;
    status)  last_run; show_status ;;
    brief)   last_run; cmd_brief ;;
    logs)    last_run; compose logs "$@" ;;
    check)   last_run; compose run --rm --no-deps relay check ;;
    survey)  cmd_survey ;;
    kill)    journal "kill $*"; cmd_kill "$@" ;;
    stop-container) journal "stop-container $*"; cmd_stop_container "$@" ;;
    *) sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
