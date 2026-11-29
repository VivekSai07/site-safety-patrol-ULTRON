#!/usr/bin/env bash
# REAL ROBOT: localise on a saved map and send goals from the dashboard (Nav2).
#
#   scripts/navigation.sh [--map NAME] [--pose X,Y,YAW]
#       DRY RUN: goals are planned and /cmd_vel published, nothing turns it into motion.
#   scripts/navigation.sh [--map NAME] --motion --operator NAME --confirm-rc-priority --confirm-estop \
#                         --confirm-clear-zone
#   scripts/navigation.sh [--map NAME] --standin
#       NO ROBOT: a stand-in B2 on the saved map follows Nav2 (scripts/robot/standin_robot.py); needs an
#       isolated network (ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1). scripts/replay_demo.sh uses it.
#
# --map   a map saved by mapping.sh or explore.sh under runs/maps/ (default: latest)
# --pose  where the robot stands in that map, metres and radians (default 0,0,0: the spot and heading
#         where the mapping run STARTED). There is no "set initial pose" on the dashboard: put the robot
#         there, or give the pose.
# Goals are refused, and motion disabled, unless the scan-to-map localisation check is VALID
# (docs/ROBOT_CONTAINER.md). It measures agreement with the map, not accuracy: check on the dashboard that
# the robot sits where it really is BEFORE enabling motion, and keep watching.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/robot_session.sh"
usage() { sed -n 2,19p "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
parse_args usage "$@"
[[ -z $name ]] || die "--name belongs to mapping.sh / explore.sh"
[[ -z $world ]] || die "--world belongs to explore.sh --standin (navigation uses --map)"
map=${map:-latest}
[[ $map =~ ^[A-Za-z0-9._-]+$ ]] || die "--map is a name under runs/maps/"
dir="$RUNS/maps/$map"
[[ -f $dir/map.posegraph && -f $dir/map.data ]] ||
    die "No saved map '$map' in $RUNS/maps ($(ls "$RUNS/maps" 2>/dev/null | tr '\n' ' ')). Make one: scripts/mapping.sh"
pose=${pose:-0,0,0}
num='-?[0-9]+(\.[0-9]+)?'
[[ $pose =~ ^$num,$num,$num$ ]] || die "--pose X,Y,YAW (numbers, e.g. 1.5,-0.4,1.57)"
check_motion
export ULTRON_MAP="/ultron/runs/maps/$(basename "$(readlink -f "$dir")")/map"
export ULTRON_MAP_POSE=$(awk -F, '{printf "%.4f,%.4f,%.4f", $1, $2, $3}' <<<"$pose")
preflight
echo "Map: $dir   start pose in map: $ULTRON_MAP_POSE"
session nav 0
