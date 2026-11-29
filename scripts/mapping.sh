#!/usr/bin/env bash
# REAL ROBOT: build a map while the operator drives with the remote; watch it live on the dashboard.
#
#   scripts/mapping.sh [--name NAME] [--no-save]
#
# Starts (scripts/robot.sh up map): dashboard + ROS bridge, lidar odometry, SLAM, camera relay, pipeline.
# This script gives the software no way to move the robot. Ctrl+C saves the map to runs/maps/NAME
# (default: date-time; runs/maps/latest points to it) and stops everything.
# Test on a recording instead of the robot (isolated network):
#   export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
#   scripts/mapping.sh --bag-test          then, in another shell:  scripts/robot.sh play BAG
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/robot_session.sh"
usage() { sed -n 2,12p "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
parse_args usage "$@"
((motion)) && die "mapping.sh never moves the robot: drive with the remote (explore.sh for autonomous exploration)."
[[ -z $map && -z $pose ]] || die "--map/--pose belong to navigation.sh"
preflight
session map 1
