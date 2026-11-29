#!/usr/bin/env bash
# REAL ROBOT: autonomous exploration (Nav2 + explore_lite) while mapping. Press "Let it look around" (Robot tab) on
# the dashboard.
#
#   scripts/explore.sh [--name NAME] [--no-save]
#       DRY RUN: the whole chain plans and publishes /cmd_vel, nothing turns it into motion.
#   scripts/explore.sh --motion --operator NAME --confirm-rc-priority --confirm-estop --confirm-clear-zone
#       The B2 motion bridge also starts, DISABLED until the operator enables it (command shown on screen).
#       Only after docs/FIRST_MOTION.md has passed on this robot.
#
# Ctrl+C saves the map to runs/maps/NAME and stops everything.
# Draw no-cross lines on the dashboard BEFORE starting exploration (doors, glass walls).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/robot_session.sh"
usage() { sed -n 2,13p "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
parse_args usage "$@"
[[ -z $map && -z $pose ]] || die "--map/--pose belong to navigation.sh"
check_motion
preflight
session auto 1
