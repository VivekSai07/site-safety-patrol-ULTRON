# Shared by scripts/mapping.sh, navigation.sh and explore.sh (sourced, not run). REAL ROBOT sessions on
# top of scripts/robot.sh: start one mode, wait for the dashboard, follow the log, and on Ctrl+C save the
# map (mapping, explore) and stop everything.
#
# Motion is OFF unless --motion is given together with the operator's name and the three confirmations of
# docs/FIRST_MOTION.md. Even then the motion bridge starts DISABLED: nothing moves until the operator
# publishes the enable shown on screen.
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$SCRIPTS")"
RUNS="${ULTRON_RUNS_DIR:-$REPO/runs}"
PORT="${DASHBOARD_PORT:-8000}"

motion=0 operator='' rc_ok=0 estop_ok=0 zone_ok=0 sim_time=0 standin=0 save=1 name='' map='' pose='' world=''

die() { echo "$*" >&2; exit 2; }

parse_args() {  # parse_args USAGE_FUNCTION "$@"
    local usage=$1; shift
    while (($#)); do
        case $1 in
            --motion) motion=1 ;;
            --operator) operator=${2:?--operator NAME}; shift ;;
            --confirm-rc-priority) rc_ok=1 ;;
            --confirm-estop) estop_ok=1 ;;
            --confirm-clear-zone) zone_ok=1 ;;
            --bag-test) sim_time=1 ;;
            --standin) standin=1 ;;
            --world) world=${2:?--world NAME}; shift ;;
            --no-save) save=0 ;;
            --name) name=${2:?--name NAME}; shift ;;
            --map) map=${2:?--map NAME}; shift ;;
            --pose) pose=${2:?--pose X,Y,YAW}; shift ;;
            -h|--help) $usage; exit 0 ;;
            *) echo "unknown argument: $1" >&2; $usage >&2; exit 2 ;;
        esac
        shift
    done
    [[ -z $name || ($name =~ ^[A-Za-z0-9._-]+$ && $name != latest) ]] || die "--name: letters, digits, . _ - (not 'latest')"
}

check_motion() {
    ((motion)) || return 0
    ((sim_time)) && die "REFUSING: --motion with --bag-test (recordings never drive the robot)."
    if [[ -z $operator || $rc_ok -eq 0 || $estop_ok -eq 0 || $zone_ok -eq 0 ]]; then
        cat >&2 <<'EOF'
REFUSING to start with motion.

--motion needs all of:
  --operator NAME          who holds the remote for this session
  --confirm-rc-priority    the remote overrides software commands, checked on THIS robot
  --confirm-estop          a second person can reach a working E-stop
  --confirm-clear-zone     the area is measured, flat and clear

Run docs/FIRST_MOTION.md first. The software cannot check any of these for you.
EOF
        exit 2
    fi
}

preflight() {
    command -v docker >/dev/null || die "docker not found."
    docker image inspect "${ULTRON_IMAGE:-ultron-robot:humble}" >/dev/null 2>&1 ||
        die "Robot image not built. Once: scripts/robot.sh build  (docs/ROBOT_CONTAINER.md; on the Jetson set ULTRON_BASE)."
    if ((motion)); then
        [[ -n ${ULTRON_B2_INTERFACE:-} ]] ||
            die "REFUSING --motion: export ULTRON_B2_INTERFACE=<network interface to the B2> (e.g. eno1)."
        ip link show "$ULTRON_B2_INTERFACE" >/dev/null 2>&1 ||
            die "REFUSING --motion: no network interface '$ULTRON_B2_INTERFACE' on this computer."
        docker run --rm --network none --entrypoint python "${ULTRON_IMAGE:-ultron-robot:humble}" \
            -c 'import unitree_sdk2py' >/dev/null 2>&1 ||
            die "REFUSING --motion: the robot image has no Unitree SDK (unitree_sdk2py), so the motion bridge cannot run in it."
    fi
    if ((standin)); then
        ((motion)) && die "REFUSING: --standin with --motion (the stand-in replaces the robot)."
        ((sim_time)) && die "--standin runs on the wall clock: drop --bag-test."
        [[ ${ROS_DOMAIN_ID:-0} != 0 && ${ROS_LOCALHOST_ONLY:-0} == 1 ]] ||
            die "--standin publishes a lidar topic: export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 (never the robot network)"
    fi
    export ULTRON_STANDIN=$standin
    if ((sim_time)); then
        export ULTRON_SIM_TIME=1
        [[ ${ROS_DOMAIN_ID:-0} != 0 && ${ROS_LOCALHOST_ONLY:-0} == 1 ]] ||
            die "--bag-test needs an isolated network: export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1"
    else
        export ULTRON_SIM_TIME=0
    fi
}

session() {  # session ROBOT_MODE SAVE_MAP(0|1)
    local mode=$1 save_map=$2
    export ULTRON_MOTION=$motion
    stop_session() {
        trap - INT TERM EXIT
        [[ -n ${tail_pid:-} ]] && kill "$tail_pid" 2>/dev/null
        echo
        if ((save_map && save)); then
            local n=${name:-$(date +%Y%m%d-%H%M%S)}
            echo "Saving the map as '$n' ..."
            "$SCRIPTS/robot.sh" savemap "$n" || echo "WARNING: the map was NOT saved." >&2
        fi
        echo "Stopping the robot stack ..."
        "$SCRIPTS/robot.sh" down || echo "WARNING: could not stop; run scripts/robot.sh down" >&2
    }
    # handlers first: a Ctrl+C while the stack is still starting must stop it too
    trap stop_session EXIT
    trap 'exit 0' INT TERM
    "$SCRIPTS/robot.sh" up "$mode"

    local ok=0
    for _ in $(seq 60); do
        curl -fs -m 2 "http://127.0.0.1:$PORT/api/sites" >/dev/null 2>&1 && { ok=1; break; }
        sleep 1
    done
    ((ok)) || die "The dashboard did not answer on port $PORT (scripts/robot.sh logs dashboard)."

    echo
    echo "=============================================================="
    echo " Dashboard:  http://127.0.0.1:$PORT      (other computer: http://$(hostname -I 2>/dev/null | awk '{print $1}'):$PORT)"
    echo "             The dashboard has no login: use a trusted network only."
    echo " Status:     scripts/robot.sh status      (are the lidar and camera topics arriving?)"
    echo " Logs:       scripts/robot.sh logs nav -f"
    if ((motion)); then
        echo " MOTION:     bridge started DISABLED. Operator: $operator. Remote in hand."
        echo "             Enable (in a second terminal):   scripts/robot.sh motion enable"
        echo "             Disable:                         scripts/robot.sh motion disable"
        echo "             Touching the remote takes over. To stop everything: Ctrl+C here."
    elif ((standin)); then
        echo " STAND-IN:   no robot. A simulated B2 on the saved map follows Nav2 (only while localisation is VALID)."
        echo "             Set a goal on the dashboard map."
    else
        echo " MOTION:     OFF. Nothing here can move the robot; drive it with the remote."
    fi
    echo " Ctrl+C:     $( ((save_map && save)) && echo 'save the map, then ' )stop everything."
    echo "=============================================================="
    # in the background + wait: a trapped signal interrupts `wait` at once, but not a foreground command
    tail -n 5 -F "$RUNS/robot/logs/launch.log" &
    tail_pid=$!
    wait "$tail_pid"
}
