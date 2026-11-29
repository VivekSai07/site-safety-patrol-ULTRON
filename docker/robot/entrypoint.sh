#!/usr/bin/env bash
# Container entry: ROS (and explore_lite) sourced, then the launcher for the mode (manual | map | auto | shell).
# no `set -u`: ROS setup files read unset variables
source /opt/ros/humble/setup.bash
source /opt/explore_ws/install/setup.bash
cd /ultron || { echo "The repo is not mounted at /ultron (see docker/robot/compose.yaml)." >&2; exit 2; }
case ${1:-manual} in
    shell) shift; exec bash "$@" ;;
    manual|map|nav|auto) exec scripts/robot/launch.sh "$@" ;;
    *) exec "$@" ;;
esac
