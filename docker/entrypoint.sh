#!/usr/bin/env bash
# Source the image overlays, build the mounted robot description packages (if
# any) and run the given command in that environment.

source /opt/revised_planning_server/install/setup.bash

if [[ -n "${ROBOT_DESCRIPTIONS_SRC:-}" ]]; then
  if [[ ! -d "${ROBOT_DESCRIPTIONS_SRC}" ]]; then
    echo "ROBOT_DESCRIPTIONS_SRC=${ROBOT_DESCRIPTIONS_SRC} is not a directory" >&2
    exit 1
  fi

  workspace="${ROBOT_DESCRIPTIONS_WS:-/opt/robot_descriptions}"
  echo "Building robot descriptions from ${ROBOT_DESCRIPTIONS_SRC}"
  colcon --log-base "${workspace}/log" build \
    --base-paths "${ROBOT_DESCRIPTIONS_SRC}" \
    --build-base "${workspace}/build" \
    --install-base "${workspace}/install" \
    --cmake-args -DBUILD_TESTING=OFF \
    || { echo "Building the robot descriptions failed" >&2; exit 1; }

  source "${workspace}/install/local_setup.bash"
  unset workspace
fi

exec "$@"
