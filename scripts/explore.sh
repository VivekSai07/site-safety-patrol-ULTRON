#!/usr/bin/env bash
# REAL ROBOT: autonomous exploration (Nav2 + explore_lite) while mapping. Press "Let it look around" (Robot tab) on
# the dashboard.
#
#   scripts/explore.sh [--name NAME] [--no-save]
#       DRY RUN: the whole chain plans and publishes /cmd_vel, nothing turns it into motion.
#   scripts/explore.sh --motion --operator NAME --confirm-rc-priority --confirm-estop --confirm-clear-zone
#       The B2 motion bridge also starts, DISABLED until the operator enables it (command shown on screen).
#       Only after docs/FIRST_MOTION.md has passed on this robot.
#   scripts/explore.sh --standin --world MAP [--name NAME]
#       NO ROBOT: a stand-in B2 (scripts/robot/standin_robot.py) explores the room of a saved map (runs/maps/MAP,
#       e.g. one made from a recording) starting from an EMPTY map; SLAM maps it as it drives. Isolated network
#       only (ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1). The stand-in starts where MAP's mapping run started.
#
# Ctrl+C saves the map to runs/maps/NAME and stops everything.
# Draw no-cross lines on the dashboard BEFORE starting exploration (doors, glass walls).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/robot_session.sh"
usage() { sed -n 2,17p "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
parse_args usage "$@"
[[ -z $map && -z $pose ]] || die "--map/--pose belong to navigation.sh"
if ((standin)); then
    [[ $world =~ ^[A-Za-z0-9._-]+$ && -f $RUNS/maps/$world/map.yaml ]] ||
        die "--standin needs --world MAP, a saved map in $RUNS/maps ($(ls "$RUNS/maps" 2>/dev/null | tr '\n' ' '))"
    export ULTRON_STANDIN_WORLD="/ultron/runs/maps/$(basename "$(readlink -f "$RUNS/maps/$world")")/map"
    export ULTRON_MAP_POSE=0.0,0.0,0.0
else
    [[ -z $world ]] || die "--world needs --standin"
fi
check_motion
preflight
session auto 1
