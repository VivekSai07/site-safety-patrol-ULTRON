#!/usr/bin/env bash
# Inside the robot container (docker/robot/entrypoint.sh): start everything for one mode and keep it running.
#
#   manual  dashboard + ROS bridge, camera relay, pipeline (operator drives by remote; the pipeline maps
#           objects with its own lidar odometry and shows on the dashboard what to look at)
#   map     manual + lidar odometry (odom -> base_link), pointcloud_to_laserscan, slam_toolbox: a live /map
#           and the robot's pose on the dashboard; the pipeline places objects in that map
#   nav     localisation on a saved map (ULTRON_MAP) + Nav2; goals from the dashboard, no exploration.
#   auto    map + Nav2 + explore_lite (Let it look around on the dashboard); the pipeline sends view goals.
#           Nav2's /cmd_vel moves the robot only through scripts/b2_motion_bridge.py, started only with
#           ULTRON_MOTION=1 (otherwise nothing turns /cmd_vel into motion)
#
# Each process restarts when it exits (3 s later); logs: $ULTRON_RUNS/logs/<name>.log. Stop: the container's
# TERM (scripts/robot.sh down) stops them all. Settings come from the environment (docker/robot/compose.yaml).
# no `set -u`: ROS setup files read unset variables
# compose passes every setting, unset ones as "": an empty OPENAI_BASE_URL or DDS profile path is not "unset"
for name in OPENAI_API_KEY OPENAI_BASE_URL ULTRON_VLM_MODEL ULTRON_TRIAGE_MODEL ULTRON_DETECTOR_IMGSZ CYCLONEDDS_URI \
            MISSION EXPLORE_COMMAND PIPELINE_EXTRA RELAY_EXTRA; do
    [[ -z ${!name} ]] && unset "$name"
done
MODE=${1:-manual}
case $MODE in manual|map|nav|auto) ;; *) echo "mode: manual | map | nav | auto" >&2; exit 2 ;; esac
if [[ $MODE == nav && ! -f ${ULTRON_MAP:-}.posegraph ]]; then
    echo "mode nav needs ULTRON_MAP=<saved map prefix> (scripts/navigation.sh sets it)" >&2; exit 2
fi
DRIVES=$([[ $MODE == auto || $MODE == nav ]] && echo 1 || echo 0)   # Nav2 runs
# no exploring on a saved map: a command that exits at once (a STRING: a bare "false" is read as a bool)
if [[ $MODE == nav ]]; then EXPLORE_COMMAND="false nav-mode-no-exploration"; fi
REPO=/ultron
RUNS=${ULTRON_RUNS:-$REPO/runs/robot}
LOGS=$RUNS/logs
PORT=${DASHBOARD_PORT:-8000}
RELAY=${RELAY_PORT:-5600}
MISSION=${MISSION:-ROBOT-$(date +%m%d-%H%M)}
SITE=${SITE:-demo-site}
MODELS=${ULTRON_MODELS:-/opt/ultron/models}
mkdir -p "$LOGS" "$RUNS/data"
cd "$REPO"

SIM=${ULTRON_SIM_TIME:-0}   # 1: a recording played with --clock (scripts/robot.sh play), never on the robot
SIMBOOL=$([[ $SIM == 1 ]] && echo true || echo false)

log() { echo "$(date +%T) [launch] $*" | tee -a "$LOGS/launch.log"; }

# run NAME CMD...: CMD in the background, restarted 3 s after it exits, output appended to its log
run() {
    local name=$1; shift
    (
        while true; do
            echo "=== $(date '+%F %T') start: $*" >> "$LOGS/$name.log"
            "$@" >> "$LOGS/$name.log" 2>&1
            echo "=== $(date '+%F %T') exited with $?; restarting in 3 s" >> "$LOGS/$name.log"
            sleep 3
        done
    ) &
    log "$name started (log: $LOGS/$name.log)"
}

trap 'log "stopping"; trap - TERM INT; kill 0; wait; exit 0' TERM INT

log "mode $MODE$([[ $SIM == 1 ]] && echo ' (SIM TIME: recordings only)'), mission $MISSION, dashboard :$PORT, relay :$RELAY, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, RMW=${RMW_IMPLEMENTATION:-default}"

# The pipeline (objects, photos, the Ask tab's memory) runs in one of three ways:
#   full  a vision model is configured (OPENAI_API_KEY, from the repo's .env via scripts/robot.sh, or OPENAI_BASE_URL)
#   free  no model: detector only (--no-verify --no-sweep), the model address points nowhere so nothing is ever
#         sent or paid for; the Ask tab answers from templates. Objects and photos still fill the memory
#   off   stand-in runs (ULTRON_STANDIN=1): no camera, and the pipeline's own view goals would fight the operator's
if [[ ${ULTRON_STANDIN:-0} == 1 ]]; then PIPELINE_MODE=off
elif [[ -n ${OPENAI_API_KEY:-} || -n ${OPENAI_BASE_URL:-} ]]; then PIPELINE_MODE=full
else PIPELINE_MODE=free; fi
ASK_ARGS=()
[[ $PIPELINE_MODE == full ]] || ASK_ARGS=(--ask-model none)

# 1. dashboard and its ROS bridge (map, pose, goals, exploration, obstacle cloud)
# --memory: the pipeline's object maps (its --data below; with --map-id they live in --sites, runs/sites under $MODELS) for the Ask tab
run dashboard python -m ultron.dashboard --goals --lan --port "$PORT" --db "$RUNS/dashboard.sqlite" --media "$RUNS/media" \
    --memory "$RUNS/data" --memory "$MODELS/runs/sites" "${ASK_ARGS[@]}"
for _ in $(seq 50); do curl -fs "http://127.0.0.1:$PORT/api/sites" >/dev/null 2>&1 && break; sleep 0.2; done
EXPLORE=${EXPLORE_COMMAND:-ros2 run explore_lite explore --ros-args -p use_sim_time:=$SIMBOOL -p costmap_topic:=/map_fenced -p costmap_updates_topic:=/map_fenced_updates -p return_to_init:=false -p min_frontier_size:=0.4 -p progress_timeout:=40.0 -p transform_tolerance:=1.0}
run bridge python scripts/dashboard_bridge.py --ros-args -p use_sim_time:=$SIMBOOL -p dashboard_url:="http://127.0.0.1:$PORT" \
    -p explore_command:="$EXPLORE" \
    -p localization_gate:=true -p goal_clearance_m:=0.6   # B2 footprint circumradius (1.1 x 0.5 m)

# 2. localisation and the map (map, auto). ULTRON_LOCALIZATION picks who publishes /odom, /scan, /map and
#    TF map -> odom -> base_link: team_kiss (default: lidar_odometry.py + slam_toolbox below) or Om's ros2_ws
#    stack through ultron_b2_bringup team_adapter.launch.py: om_mola | om_kiss | om_b2 (needs ros2_ws built;
#    docs/b2_ros_stack/INTEGRATION_ADAPTERS.md). Exactly one backend runs.
if [[ $MODE != manual ]]; then
    LOCALIZATION=${ULTRON_LOCALIZATION:-team_kiss}
    NAV=$([[ $DRIVES == 1 ]] && echo true || echo false)
    if [[ $MODE == nav && $LOCALIZATION != team_kiss ]]; then
        log "mode nav (saved slam_toolbox map) needs ULTRON_LOCALIZATION=team_kiss, not '$LOCALIZATION': using team_kiss"
        LOCALIZATION=team_kiss
    fi
    case $LOCALIZATION in
    team_kiss)
        map_args=()
        [[ $MODE == nav ]] && map_args=(map:="$ULTRON_MAP" map_pose:="${ULTRON_MAP_POSE:-0.0,0.0,0.0}")
        run odometry python scripts/robot/lidar_odometry.py --cloud "${CLOUD_TOPIC:-/scan_cloud}"
        run nav ros2 launch "$REPO/launch/robot_nav.launch.py" nav:="$NAV" \
            cloud:="${CLOUD_TOPIC:-/scan_cloud}" use_sim_time:=$SIMBOOL "${map_args[@]}"
        ;;
    om_mola|om_kiss|om_b2)
        if [[ -f $REPO/ros2_ws/install/setup.bash ]]; then
            run odometry bash -c "source '$REPO/ros2_ws/install/setup.bash' && exec ros2 launch ultron_b2_bringup \
                team_adapter.launch.py backend:=$LOCALIZATION cloud:=${CLOUD_TOPIC:-/scan_cloud} use_sim_time:=$SIMBOOL"
            run nav ros2 launch "$REPO/launch/robot_nav.launch.py" nav:="$NAV" slam:=false use_sim_time:=$SIMBOOL
        else
            log "ULTRON_LOCALIZATION=$LOCALIZATION needs $REPO/ros2_ws/install (colcon build): no localization, no map"
        fi
        ;;
    *) log "ULTRON_LOCALIZATION must be team_kiss | om_mola | om_kiss | om_b2, not '$LOCALIZATION': no localization" ;;
    esac
fi

# 3. motion: only in auto and only when asked for
if [[ $DRIVES == 1 && ${ULTRON_MOTION:-0} == 1 ]]; then
    if [[ -f scripts/b2_motion_bridge.py ]]; then
        run motion python scripts/b2_motion_bridge.py --iface "${ULTRON_B2_INTERFACE:?set ULTRON_B2_INTERFACE}" \
            --domain "${ULTRON_B2_DOMAIN:-0}" --dashboard "http://127.0.0.1:$PORT"
    else
        log "ULTRON_MOTION=1 but scripts/b2_motion_bridge.py is missing: Nav2's /cmd_vel moves nothing"
    fi
elif [[ ($MODE == nav || $MODE == auto) && ${ULTRON_STANDIN:-0} == 1 ]]; then
    # no robot: a stand-in B2 follows /cmd_vel in a world made of a saved map (nav: the map it localises on;
    # auto: ULTRON_STANDIN_WORLD, explored from an empty map) and publishes the lidar (refuses the robot network)
    run standin python scripts/robot/standin_robot.py --map "${ULTRON_STANDIN_WORLD:-$ULTRON_MAP}" \
        --pose "${ULTRON_MAP_POSE:-0.0,0.0,0.0}" \
        --cloud "${CLOUD_TOPIC:-/scan_cloud}" --log "$LOGS/standin_poses.csv"
elif [[ $DRIVES == 1 ]]; then
    log "$MODE without ULTRON_MOTION=1: Nav2 plans and publishes /cmd_vel, nothing turns it into motion"
fi

# 4. the pipeline (PIPELINE_MODE above)
navigator=operator
[[ $MODE == auto ]] && navigator=dashboard   # nav: only the operator sets goals; auto: the pipeline asks for views
PIPELINE_CMD="cd '$MODELS' && exec python -m ultron.pipeline online --source relay:$RELAY \
    --detector yolo:$MODELS/yoloe-11l-seg.pt --interval 0 --navigator $navigator --candidates lidar \
    --dashboard http://127.0.0.1:$PORT --mission $MISSION --site $SITE --data $RUNS/data"
if [[ $PIPELINE_MODE == free ]]; then
    log "no OPENAI_API_KEY: pipeline in FREE mode (detector only, no model calls); Ask answers from templates. Key: .env"
    run pipeline env OPENAI_API_KEY=none OPENAI_BASE_URL=http://127.0.0.1:9/v1 \
        bash -c "$PIPELINE_CMD --no-verify --no-sweep ${PIPELINE_EXTRA:-}"
    run frames python scripts/robot/camera_frames.py --dashboard "http://127.0.0.1:$PORT" --cameras front_depth
elif [[ $PIPELINE_MODE == off ]]; then
    log "stand-in: pipeline NOT started (no camera); the Ask tab still answers from the memory of earlier runs"
    if [[ $MODE != manual ]]; then  # the dashboard draws the robot only during a mission: start one for the map
        MISSION="$MISSION-$MODE-$(date +%H%M%S)"
        curl -fs -m 5 -H 'Content-Type: application/json' -o /dev/null "http://127.0.0.1:$PORT/api/missions" \
            -d "{\"mission_id\": \"$MISSION\", \"site_id\": \"$SITE\", \"synthetic\": false}" &&
            log "mission $MISSION started (robot pose on the dashboard, no pipeline)" ||
            log "could not start a mission: the dashboard shows the map without the robot"
    fi
    # the camera and depth images on the dashboard (the pipeline would send them; it is not running)
    run frames python scripts/robot/camera_frames.py --dashboard "http://127.0.0.1:$PORT"
else
    # cwd: the detector's weights (YOLOE and its text encoder) are baked into the image there
    run pipeline bash -c "$PIPELINE_CMD ${PIPELINE_EXTRA:-}"
    run frames python scripts/robot/camera_frames.py --dashboard "http://127.0.0.1:$PORT" --cameras front_depth
fi

# 5. the camera relay (camera, depth, pose from TF when there is a map, lidar clouds)
sleep 2
run relay python scripts/ros_relay.py --to "127.0.0.1:$RELAY" ${RELAY_EXTRA:-}

log "up. Dashboard: http://<robot>:$PORT  (scripts/robot.sh logs NAME | status | down)"
wait
