#!/usr/bin/env bash
# NO ROBOT: watch a map being built from a B2 recording on the dashboard, then try Nav2 goals on that map.
#
#   scripts/replay_demo.sh BAG [--name NAME] [--rate RATE]
#
# 1. Mapping: scripts/mapping.sh --bag-test, and the recording played into it (scripts/robot.sh play). Open
#    the dashboard address printed below: the map grows as the recording plays.
# 2. When the recording ends, the map is saved to runs/maps/NAME (default replay-<date>).
# 3. Navigation: scripts/navigation.sh --standin on that map. A stand-in B2 (scripts/robot/standin_robot.py)
#    stands where the recording started and follows Nav2. Set goals on the dashboard (reload the page once:
#    the dashboard restarted). Ctrl+C stops everything.
#
# Isolated from any robot: ROS_DOMAIN_ID 77 (or yours, never 0) and ROS_LOCALHOST_ONLY=1. Moves nothing real.
# Needs the robot image (scripts/robot.sh build). Ctrl+C during step 1 saves the map so far and stops.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
usage() { sed -n 2,14p "$0" | sed 's/^# \{0,1\}//'; }
die() { echo "$*" >&2; exit 2; }

bag=${1:-}; [[ -n $bag && $bag != -h && $bag != --help ]] || { usage; exit 2; }
shift
name=replay-$(date +%Y%m%d-%H%M%S) rate=1.0
while (($#)); do
    case $1 in
        --name) name=${2:?--name NAME}; shift ;;
        --rate) rate=${2:?--rate RATE}; shift ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done
[[ -f $bag/metadata.yaml ]] || die "$bag: not a ROS 2 bag folder (no metadata.yaml)"
[[ $name =~ ^[A-Za-z0-9._-]+$ && $name != latest ]] || die "--name: letters, digits, . _ -"
[[ -e runs/maps/$name ]] && die "runs/maps/$name exists: choose another --name"
[[ $rate =~ ^[0-9]+(\.[0-9]+)?$ ]] || die "--rate: a number, e.g. 1.0"

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
[[ $ROS_DOMAIN_ID != 0 ]] || die "ROS_DOMAIN_ID 0 is the robot's network: use another (e.g. 77)"
PORT=${DASHBOARD_PORT:-8000}

if [[ -n ${OPENAI_API_KEY:-} ]] || grep -qsE '^[[:space:]]*(export[[:space:]]+)?OPENAI_API_KEY=.+' .env; then
    echo "== vision model: OpenAI key found: objects verified, Ask answers written by the model"
else
    echo "== vision model: none (.env has no OPENAI_API_KEY): free mode, detector only, Ask answers from templates"
fi
echo "== 1/3 mapping from $bag"
scripts/mapping.sh --bag-test --name "$name" &   # TERM (not INT: ignored by background jobs) saves and stops
mapping=$!
trap 'echo; echo "stopping: the map so far is saved"; kill -TERM $mapping 2>/dev/null; wait $mapping; exit 130' INT TERM
for _ in $(seq 90); do
    curl -fs -m 2 "http://127.0.0.1:$PORT/api/sites" >/dev/null 2>&1 && break
    kill -0 $mapping 2>/dev/null || die "mapping.sh stopped (see above)"
    sleep 1
done
sleep 5   # let the mapping stack subscribe before the first message
echo
echo "############################################################################"
echo "  OPEN THE DASHBOARD:  http://localhost:$PORT    (the map builds as the recording plays)"
echo "############################################################################"
scripts/robot.sh play "$bag" "$rate" >runs/robot/logs/play.log 2>&1 || echo "player exited with $?"
echo "== 2/3 recording finished: saving the map as '$name'"
sleep 5   # the last scans reach the map
kill -TERM $mapping
wait $mapping || true
trap - INT TERM
[[ -f runs/maps/$name/map.posegraph ]] || die "the map was not saved (scripts/robot.sh logs nav)"

echo "== 3/3 navigation on '$name' with a stand-in robot"
echo "   Reload the dashboard page, wait for the robot (localisation VALID), then set a goal on the map."
echo "   Ask tab (Fragen): questions about what the robot found during the recording, with its photos."
exec scripts/navigation.sh --standin --map "$name" --pose 0,0,0
