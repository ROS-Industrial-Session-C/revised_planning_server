# Docker

Runs the revised planning server and the trajectory conversion service. MoveIt,
ros2_control and robot_state_publisher are not started here.

## Images

`Dockerfile` has two stages:

- `tesseract_ros2` → `tesseract_ros2:jazzy-0.35`: the upstream
  `ghcr.io/tesseract-robotics/tesseract_ros2:jazzy-0.35` image plus the packages
  in `dependencies.repos` (typed planning interfaces and the patched
  `tesseract_rosutils`).
- `tesseract_ros2_moveit_simple_planning_server` →
  `tesseract_ros2_moveit_simple_planning_server:jazzy-0.35`: builds
  `revised_planning_server` and `tesseract_planning_conversions` from this
  repository on top of the first stage.

The dependencies are cloned over SSH, so an SSH agent with access to the
repositories is required during the build.

```sh
export CURRENT_UID="$(id -u):$(id -g)"
docker compose build                                   # final image
docker compose --profile base build tesseract_ros2     # also tag the first stage
```

## Robot configuration

All robot specific settings live in `.env`:

| Variable | Purpose |
| --- | --- |
| `ROBOT_DESCRIPTIONS_IMAGE` | Data-only image with the robot descriptions. |
| `ROBOT_DESCRIPTION_FILE` | URDF or xacro file. |
| `ROBOT_DESCRIPTION_SEMANTIC_FILE` | SRDF or xacro file. |
| `KINEMATICS_PLUGINS_FILE` | Tesseract kinematics plugin config; replaces the one in the SRDF. |
| `INITIAL_POSITIONS_FILE` | Optional, passed to xacro as `initial_positions_file:=`. |
| `XACRO_ARGS` | Optional extra xacro arguments (`name:=value ...`). |

File settings accept `package://<package>/<path>` or an absolute path inside the
container.

### Robot descriptions

The descriptions are not part of the planning server image. They come from a
data-only image that the robot's repository builds: an ament prefix in
`/opt/robot_descriptions` with the description packages, the MoveIt config (for
the SRDF) and the apt description packages they depend on (e.g. `ur_description`).
`revised_planning_server` and `robot_rviz` mount it read-only (Docker image
mount), and `entrypoint.sh` appends it to `AMENT_PREFIX_PATH`, so the packages of
the planning server image take precedence.

For the UR cell:

```sh
docker compose --profile descriptions build simple_ur_cell_descriptions   # in simple_ur_cell/docker
```

To switch robots, build that robot's descriptions image, set
`ROBOT_DESCRIPTIONS_IMAGE` and the description files in `.env`, and recreate the
containers with `docker compose up -d --force-recreate`; the planning server image
is not rebuilt. After rebuilding a descriptions image under the same tag, recreate
the containers too. The descriptions image may only contain data: the URDF has to
be the plain description, without ros2_control (no driver packages are needed).

## Run

```sh
docker compose up -d revised_planning_server trajectory_conversion_service
docker compose logs -f revised_planning_server
```

`robot_rviz` starts RViz with the TesseractWorkbench display, showing the
environment published by the planning server and the joint states on
`/joint_states`. It needs X11 (`DISPLAY`, `XAUTHORITY`) and the host's
`VIDEO_GID` / `RENDER_GID` from `.env`:

```sh
docker compose up -d robot_rviz
```

The controller manager and `robot_state_publisher` are not part of this setup.
For the UR cell, start the mock hardware from `simple_ur_cell/docker` first:

```sh
docker compose up -d simple_ur_cell_mock   # in simple_ur_cell/docker
```

After a network change (WiFi, VPN, suspend) recreate the containers with
`docker compose up -d --force-recreate`, since DDS keeps the address it
started with.

Interactive shell with the same environment:

```sh
docker compose run --rm revised_planning_server bash
```

Stop and remove the containers:

```sh
docker compose down
```
