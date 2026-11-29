#!/usr/bin/env bash
# Entry point of the relay container (Dockerfile.relay). Subscribes only.
#
#   relay-entry.sh           wait until camera frames arrive, then relay to 127.0.0.1:$RELAY_PORT
#   relay-entry.sh check     the sensor table once per DDS setting, then exit (0 if the camera is live)
#
# The drivers run on the host, started by whoever started them, and the container cannot know
# which DDS setting reaches them. So each is measured (dds_probe.py), in this order, and the first
# that gets 8 camera frames a second through is used; failing that, the one that gets the most:
#   shm      Fast DDS as shipped: shared memory with the host. Works only with ipc: host and the
#            drivers' user id (compose.yaml sets both).
#   udp      Fast DDS over UDP only (fastdds-udp.xml): works whoever runs the drivers.
#   cyclone  CycloneDDS: for drivers that run on CycloneDDS.
# (Measured with stand-in drivers, 2026-11-29. Drivers on Fast DDS: shm 11 Hz, udp 9 Hz, cyclone lost
# the 2.7 MB colour images; shm as another user or without host IPC received nothing. Drivers on
# CycloneDDS: cyclone was the best of the three. Hence measuring instead of assuming.)
# ULTRON_DDS=shm|udp|cyclone pins one. If none receives frames the drivers are not running (or use
# another ROS_DOMAIN_ID); this keeps trying every few seconds and starts once they do.
# no `set -u`: ROS setup files read unset variables
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP="$(cd "$HERE/../.." && pwd)"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
unset ROS_LOCALHOST_ONLY

dds() {  # dds MODE: set this shell's DDS environment
    unset RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE
    case "$1" in
        shm)     export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ;;
        udp)     export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$HERE/fastdds-udp.xml" ;;
        cyclone) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ;;
        *) echo "unknown ULTRON_DDS '$1' (shm, udp or cyclone)" >&2; exit 2 ;;
    esac
}

frames() {  # frames MODE [--table]: camera frames per second that arrive with MODE ("0.0": none)
    ( dds "$1"; shift; python3 "$HERE/dds_probe.py" --seconds 3 "$@" 2>&1 )
}

modes="${ULTRON_DDS:-cyclone shm udp}"

if [ "${1:-}" = "check" ]; then
    result=1
    for mode in $modes; do
        echo "===== DDS setting: $mode (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
        out=$(frames "$mode" --table); status=$?
        printf '%s\n' "$out" | grep -v '^FRAMES'
        echo "camera frames reaching the relay: $(printf '%s\n' "$out" | sed -n 's/^FRAMES //p') per second"
        [ $status -eq 0 ] && result=0
    done
    exit $result
fi

echo "relay: looking for camera frames (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, DDS settings: $modes)"
attempt=0
while :; do
    best="" best_rate=0 report=""
    for mode in $modes; do
        out=$(frames "$mode"); status=$?
        rate=$(printf '%s\n' "$out" | sed -n 's/^FRAMES //p')
        report="$report $mode=${rate:-error}"
        # a later setting replaces an earlier one only when clearly better (measurements are noisy)
        if [ $status -eq 0 ] && awk -v a="${rate:-0}" -v b="$best_rate" 'BEGIN { exit !(a > b * 1.5) }'; then
            best="$mode"; best_rate="$rate"
        fi
        # good enough: take it without measuring the rest (the relay forwards 8 frames a second)
        awk -v a="$best_rate" 'BEGIN { exit !(a >= 8) }' && break
    done
    if [ -n "$best" ]; then
        echo "relay: camera frames per second by DDS setting:$report -> using '$best'"
        dds "$best"
        # shellcheck disable=SC2086
        exec python3 "$APP/scripts/ros_relay.py" --to "127.0.0.1:${RELAY_PORT:-5600}" ${RELAY_ARGS:-}
    fi
    attempt=$((attempt + 1))
    if [ $((attempt % 6)) -eq 1 ]; then  # on the first try and about every minute after
        echo "relay: no camera frames ($report ). Are the robot's sensor drivers running, in ROS_DOMAIN_ID=$ROS_DOMAIN_ID?"
        [ -n "$out" ] && printf '%s\n' "$out" | grep -v '^FRAMES' | tail -5 | sed 's/^/    /'
    fi
    sleep 5
done
