#!/usr/bin/env bash
# Isolated K2 keyboard demo: domain 71 localhost, recorder only, no robot.
# Starts the cmd_vel bridge in --record mode plus a synthetic RC-clear signal,
# runs the WASD reader in the foreground, then cleans up and prints the log.
set -euo pipefail

repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
out="$repo/runs/phase2-readiness-20261128"
log="$out/keyboard_try.jsonl"
bridge_log="$out/keyboard_try_bridge.log"
rc_log="$out/keyboard_try_rc.log"
py="$repo/.venv-teamultron/bin/python"
mkdir -p "$out"
rm -f "$log" "$bridge_log" "$rc_log"

set +u  # ROS setup scripts read unset variables
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID=71
export ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$repo/src${PYTHONPATH:+:$PYTHONPATH}"

ros2 topic pub -r 20 /ultron/rc_active std_msgs/msg/Bool "{data: false}" > "$rc_log" 2>&1 &
rc_pid=$!
"$py" -m ultron.autonomy.cmd_vel_bridge --record "$log" --topic /cmd_vel \
    --rc-topic /ultron/rc_active > "$bridge_log" 2>&1 &
bridge_pid=$!

cleaned=0
cleanup() {
    [ "$cleaned" = 1 ] && return
    cleaned=1
    kill -INT "$bridge_pid" 2>/dev/null || true
    wait "$bridge_pid" 2>/dev/null || true
    kill "$rc_pid" 2>/dev/null || true
    wait "$rc_pid" 2>/dev/null || true
    echo
    echo "Recorded Move commands: $(grep -c '"method": "Move"' "$log" 2>/dev/null || echo 0)"
    echo "Log: $log"
}
trap cleanup EXIT INT TERM

for _ in $(seq 1 50); do
    grep -q "record mode" "$bridge_log" 2>/dev/null && break
    sleep 0.1
done
if ! grep -q "record mode" "$bridge_log" 2>/dev/null || ! kill -0 "$bridge_pid" 2>/dev/null; then
    echo "bridge did not start:" >&2
    cat "$bridge_log" >&2
    exit 2
fi

echo "Isolated keyboard test - no robot, domain 71 localhost."
echo "  w forward   s reverse   a left   d right   space/x stop   q quit"
"$py" -m ultron.autonomy.wasd_teleop "$@"
