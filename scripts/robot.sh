#!/usr/bin/env bash
# Moved to docker-deploy/robot.sh, with everything else for the robot container (docker-deploy/README.md).
exec "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/docker-deploy/robot.sh" "$@"
