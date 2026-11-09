#!/usr/bin/env bash
# Source the image overlays, add the mounted robot descriptions (if any) and run
# the given command in that environment.

source /opt/revised_planning_server/install/setup.bash

# The descriptions image (compose: ROBOT_DESCRIPTIONS_IMAGE) is an ament prefix.
# It is appended, not sourced as an overlay: it also holds share directories of
# tools the descriptions depend on (e.g. rviz2), and the packages of this image
# must take precedence over those.
descriptions="${ROBOT_DESCRIPTIONS_PREFIX:-/opt/robot_descriptions}"
if [[ -d "${descriptions}/share/ament_index" ]]; then
  export AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH}:${descriptions}"
fi
unset descriptions

exec "$@"
