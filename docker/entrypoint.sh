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

# The robot settings of the descriptions image (robot.env), for the variables
# that are empty or unset here: compose passes the ones set in the shell or
# .env. Only these KEY=value lines are read, the file is not sourced.
robot_env="${descriptions}/robot.env"
robot_keys='ROBOT_DESCRIPTION_FILE|ROBOT_DESCRIPTION_SEMANTIC_FILE|KINEMATICS_PLUGINS_FILE|INITIAL_POSITIONS_FILE|XACRO_ARGS|RVIZ_CONFIG_FILE'
if [[ -f "${robot_env}" ]]; then
  while IFS= read -r line || [[ -n "${line}" ]]; do
    [[ "${line}" =~ ^(${robot_keys})=(.*)$ ]] || continue
    key="${BASH_REMATCH[1]}"
    value="${BASH_REMATCH[2]}"
    if [[ "${value}" =~ ^\"(.*)\"$ || "${value}" =~ ^\'(.*)\'$ ]]; then
      value="${BASH_REMATCH[1]}"
    fi
    if [[ -z "${!key:-}" ]]; then
      export "${key}=${value}"
    fi
  done < "${robot_env}"
fi
unset descriptions robot_env robot_keys line key value

exec "$@"
