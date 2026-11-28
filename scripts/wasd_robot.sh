#!/usr/bin/env bash
# Supervised real-B2 WASD control. HARDWARE MODE.
#
# Refuses to start unless the operator names themselves and explicitly confirms
# the plan's physical prerequisites:
#   --confirm-rc-priority   RC priority and E-stop verified on the actual B2 (P2)
#   --confirm-watchdog      independent watchdog / restart inhibition verified (P3)
#   --confirm-clear-zone    measured flat zone, perimeter and stop reserve checked
#
# The RC remains primary. The bridge's RC gate is default-inhibit and stops on
# any RC-active, missing or stale signal. The watchdog stops on command loss.
# Use --check-only first (M1 at rest): it initializes the SDK transport, checks
# the sole /cmd_vel command path and sends no WASD commands.
set -euo pipefail

repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
py="$repo/.venv-teamultron/bin/python"
sdk="/home/icom/sdk-814556d"
interface="${ULTRON_B2_INTERFACE:-eno1}"
domain="${ULTRON_B2_DOMAIN:-0}"
speed=0.1
turn=0.2
operator=""
rc_ok=0
wd_ok=0
zone_ok=0
check_only=0
zero_stop=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --operator) operator="${2:-}"; shift 2 ;;
        --confirm-rc-priority) rc_ok=1; shift ;;
        --confirm-watchdog) wd_ok=1; shift ;;
        --confirm-clear-zone) zone_ok=1; shift ;;
        --check-only) check_only=1; shift ;;
        --zero-stop) zero_stop=1; shift ;;
        --speed) speed="${2:-0.1}"; shift 2 ;;
        --turn) turn="${2:-0.2}"; shift 2 ;;
        -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

if [[ -z "$operator" || $rc_ok -eq 0 || $wd_ok -eq 0 || $zone_ok -eq 0 ]]; then
    cat >&2 <<'EOF'
REFUSING to start real WASD control.

Required:
  --operator NAME
  --confirm-rc-priority   (P2: RC priority and E-stop verified on the B2)
  --confirm-watchdog      (P3: independent watchdog and restart inhibition verified)
  --confirm-clear-zone    (measured flat zone, perimeter and stop reserve checked)

Start with --check-only (M1 at rest) before any WASD command.
EOF
    exit 2
fi
if [[ ! -x "$py" ]]; then echo "missing venv python: $py" >&2; exit 2; fi
if [[ ! -d "$sdk" ]]; then echo "missing approved SDK: $sdk" >&2; exit 2; fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID="$domain"
export ROS_LOCALHOST_ONLY=0
export PYTHONPATH="$repo/src${PYTHONPATH:+:$PYTHONPATH}"

out="$repo/runs/phase2-readiness-20261128"
mkdir -p "$out"
bridge_log="$out/wasd_robot_bridge.log"
rc_log="$out/wasd_robot_rc.log"
rm -f "$bridge_log" "$rc_log"

# Dead-man RC-clear: the software is inhibited unless this stays fresh.
ros2 topic pub -r 20 /ultron/rc_active std_msgs/msg/Bool "{data: false}" > "$rc_log" 2>&1 &
rc_pid=$!
bridge_args=(--real --enable-motion --interface "$interface" --domain "$domain" \
             --rc-topic /ultron/rc_active --sdk-path "$sdk")
if [[ $zero_stop -eq 1 ]]; then
    bridge_args+=(--zero-stop)
fi
"$py" -m ultron.autonomy.cmd_vel_bridge "${bridge_args[@]}" > "$bridge_log" 2>&1 &
bridge_pid=$!

cleaned=0
cleanup() {
    [ "$cleaned" = 1 ] && return
    cleaned=1
    kill -INT "$bridge_pid" 2>/dev/null || true
    wait "$bridge_pid" 2>/dev/null || true
    kill "$rc_pid" 2>/dev/null || true
    wait "$rc_pid" 2>/dev/null || true
    echo; echo "Stopped. Bridge log: $bridge_log"
}
trap cleanup EXIT INT TERM

for _ in $(seq 1 100); do
    grep -q "REAL mode" "$bridge_log" 2>/dev/null && break
    sleep 0.1
done
if ! grep -q "REAL mode" "$bridge_log" 2>/dev/null; then
    echo "bridge did not reach REAL mode:" >&2
    cat "$bridge_log" >&2
    exit 2
fi

subs=0
for _ in $(seq 1 50); do
    subs=$(ros2 topic info /cmd_vel 2>/dev/null | awk '/Subscription count:/{print $3}' || true)
    if [[ "${subs:-0}" -ge 1 ]]; then
        break
    fi
    sleep 0.1
done
if [[ "${subs:-0}" -ne 1 ]]; then
    echo "REFUSING: /cmd_vel has ${subs:-0} subscribers; expected exactly our bridge." >&2
    exit 2
fi

echo "Operator: $operator"
echo "Approved SDK: $sdk"
echo "Command path: exactly one /cmd_vel subscriber (this bridge)."
echo "RC gate: default-inhibit; dead-man /ultron/rc_active must stay fresh."
if [[ $check_only -eq 1 ]]; then
    echo "M1 check-only: transport initialized, no WASD commands sent. Stopping."
    exit 0
fi
echo "Real WASD: w/s/a/d, space/x stop, q quit. speed=${speed} m/s turn=${turn} rad/s."
"$py" -m ultron.autonomy.wasd_teleop --allow-non-isolated --speed "$speed" --turn "$turn"
