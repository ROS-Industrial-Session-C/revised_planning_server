# Tesseract Planning Conversions

This package converts between the typed ROS 2 planning messages and native
Tesseract planning objects. It belongs on the server side because its public
API includes Tesseract C++ types; ROS clients need only the message packages.

Both conversion directions are provided where listed:

- `fromMsg()`: typed ROS message to a native Tesseract object;
- `toMsg()`: native Tesseract object to a typed ROS message.

The package contains two instruction-conversion implementations. The
prioritized `cpp_ros_conversion` implementation reports success with `bool`
and writes to output parameters. The complete structured implementation
declared in `instruction_conversions.hpp` now follows the same output-parameter
and `bool` result pattern. Profile conversions continue to use the
return-value/exception API.

## Conversion inventory

### Prioritized instruction conversions: `cpp_ros_conversion`

These conversions are declared in
`include/tesseract_planning_conversions/cpp_ros_conversion.h`. Their
implementation is currently compiled into the `instruction_conversion_service`
executable and is used by its two service callbacks.

Every row supports conversion in both directions.

| ROS or standard C++ representation | Native Tesseract representation |
|---|---|
| `std::array<double, N>` | `Eigen::VectorXd` |
| `std::vector<double>` | `Eigen::VectorXd` |
| `tesseract_planning_instruction_msgs::msg::CartesianWaypoint` | `tesseract::command_language::CartesianWaypointPoly` |
| `tesseract_planning_instruction_msgs::msg::JointWaypoint` | `tesseract::command_language::JointWaypointPoly` |
| `tesseract_planning_instruction_msgs::msg::StateWaypoint` | `tesseract::command_language::StateWaypointPoly` |
| `tesseract_planning_instruction_msgs::msg::WaypointPoly` | `tesseract::command_language::WaypointPoly` |
| `tesseract_planning_instruction_msgs::msg::ManipulatorInfo` | `tesseract::common::ManipulatorInfo` |
| `tesseract_planning_instruction_msgs::msg::MoveInstruction` | `tesseract::command_language::MoveInstructionPoly` |

### Additional instruction-conversion implementation

These conversions are declared in
`include/tesseract_planning_conversions/instruction_conversions.hpp` and are
compiled into the `tesseract_planning_conversions` shared library. Every row
supports conversion in both directions through `toMsg()` and `fromMsg()`.

| Typed ROS representation | Native Tesseract representation |
|---|---|
| `ManipulatorInfo` | `tesseract::common::ManipulatorInfo` |
| `CartesianWaypoint` | `tesseract::command_language::CartesianWaypoint` |
| `JointWaypoint` | `tesseract::command_language::JointWaypoint` |
| `StateWaypoint` | `tesseract::command_language::StateWaypoint` |
| `WaypointPoly` | `tesseract::command_language::WaypointPoly` |
| `MoveInstruction` | `tesseract::command_language::MoveInstructionPoly` |
| `CompositeInstruction` | `tesseract::command_language::CompositeInstruction` |

### Profile and collision conversions

These conversions are declared in
`include/tesseract_planning_conversions/profile_conversions.hpp` and are
compiled into the `tesseract_planning_conversions` shared library. Every row
supports conversion in both directions through `toMsg()` and `fromMsg()`.

| Typed ROS representation | Native Tesseract or TrajOpt representation |
|---|---|
| `TrajOptCartesianWaypointConfig` | `tesseract::motion_planners::TrajOptCartesianWaypointConfig` |
| `TrajOptJointWaypointConfig` | `tesseract::motion_planners::TrajOptJointWaypointConfig` |
| `CollisionCoeffData` | `trajopt_common::CollisionCoeffData` |
| `ContactManagerConfig` | `tesseract::collision::ContactManagerConfig` |
| `ContactRequest` | `tesseract::collision::ContactRequest` |
| `CollisionCheckConfig` | `tesseract::collision::CollisionCheckConfig` |
| `TrajOptCollisionConfig` | `trajopt_common::TrajOptCollisionConfig` |
| `TrajOptDefaultMoveProfile` | `tesseract::motion_planners::TrajOptDefaultMoveProfile` |
| `TrajOptDefaultCompositeProfile` | `tesseract::motion_planners::TrajOptDefaultCompositeProfile` |
| `OSQPSolverSettings` | `OSQPSettings` (`toMsg()`, and `applyMsg()` onto default-constructed settings) |
| `TrajOptSQPParameters` | `sco::BasicTrustRegionSQPParameters` |
| `TrajOptIfoptSQPParameters` | `trajopt_sqp::SQPParameters` |
| `TrajOptOSQPSolverProfile` | `tesseract::motion_planners::TrajOptOSQPSolverProfile` |
| `TrajOptIfoptDefaultMoveProfile` | `tesseract::motion_planners::TrajOptIfoptDefaultMoveProfile` |
| `TrajOptIfoptDefaultCompositeProfile` | `tesseract::motion_planners::TrajOptIfoptDefaultCompositeProfile` |
| `TrajOptIfoptOSQPSolverProfile` | `tesseract::motion_planners::TrajOptIfoptOSQPSolverProfile` |
| `SimplePlannerFixedSizeProfile` | the three `SimplePlannerFixedSize*MoveProfile` classes (`fixedSizeProfileFromMsg<Class>()`) |
| `SimplePlannerLVSProfile` | the four `SimplePlannerLVS*MoveProfile` classes (`lvsProfileFromMsg<Class>()`) |
| `DescartesDefaultMoveProfile` | `DescartesDefaultMoveProfile<float>` and `<double>` (`descartesMoveProfileFromMsg<FloatType>()`) |
| `DescartesLadderGraphSolverProfile` | `DescartesLadderGraphSolverProfile<float>` and `<double>` (`descartesSolverProfileFromMsg<FloatType>()`) |
| `MinLengthProfile` | `tesseract::task_composer::MinLengthProfile` |
| `ContactCheckProfile` | `tesseract::task_composer::ContactCheckProfile` |
| `IterativeSplineParameterizationCompositeProfile` | `tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile` |
| `IterativeSplineParameterizationMoveProfile` | `tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile` |
| `ProfilePoly` | Supported concrete `tesseract::common::Profile` objects (22 alternatives) |
| `ProfileDictionary` | `tesseract::common::ProfileDictionary` |

Where one message stands for several native classes (the Simple planner and Descartes
rows), the class is chosen by the `ProfilePoly` field, and the templated `fromMsg`
helpers take the class as a template argument. `ProfilePoly` and
`ProfileDictionary` do this dispatch for you.

Every setting in a profile message is an optional field: a sequence of at most one
element (`float64[<=1] planning_time`). `fromMsg` starts from the default-constructed
Tesseract object and overwrites only the fields the message carries, so a field left
out keeps the Tesseract default and nothing carries over from an earlier request.
`applyMsg(target, msg)` does the same onto an existing object. The nested configs of
the TrajOpt and Ifopt move profiles, the Descartes contact manager configs and the
`ContactCheck` configs are the exception: a config that is sent replaces the profile's
copy and starts from the plain config defaults (so a cost config that is sent is
enabled).

Conversion errors from `fromMsg(ProfileDictionary)` are `std::invalid_argument` and
begin with `<namespace>/<name>:`, so a request with many profiles says which one
was rejected.

### Service conversions

Both services are provided by the `instruction_conversion_service` node and
use the prioritized `cpp_ros_conversion` implementation.

| Service | Request | Response | Conversion |
|---|---|---|---|
| `/instruction_conversion/ros_to_tesseract` | `MoveInstruction[] instructions` | `string instruction_anypoly_xml` | Structured ROS move instructions to an AnyPoly-wrapped native `CompositeInstruction` XML archive |
| `/instruction_conversion/tesseract_to_ros` | `string instruction_anypoly_xml` | `MoveInstruction[] instructions` | AnyPoly-wrapped native `CompositeInstruction` XML archive to flattened structured ROS move instructions |
| `/trajectory_conversion/ros_to_tesseract` | Standard joint trajectory, initial state, monitor namespace, and description | Complete `tesseract_msgs/Trajectory` plus status | Standard ROS trajectory to the native Tesseract Workbench format with a fresh UUID |

### Not currently provided by this package

The following conversion service has been discussed but does not yet exist in
`tesseract_planning_conversions`:

- a service returning XML serialized directly as a native
  `CompositeInstruction` rather than an `AnyPoly` wrapper.

## Supported instruction model

The instruction conversion API supports:

- `ManipulatorInfo`;
- Cartesian, joint, and state waypoints;
- `WaypointPoly`;
- freespace and linear `MoveInstruction` objects;
- nonempty, flat, ordered `CompositeInstruction` programs.

The profile conversion API separately supports the implemented TrajOpt move
and composite profiles, collision configuration, profile polymorphism, and
profile dictionaries.

## Important decisions and findings

### Closed waypoint polymorphism

ROS messages do not provide arbitrary C++ polymorphism. `WaypointPoly.msg`
therefore contains three bounded alternatives: Cartesian, joint, and state.
Exactly one alternative must contain one element.

Tesseract 0.35.0 has an additional internal layer:

```text
WaypointPoly
└── CartesianWaypointPoly / JointWaypointPoly / StateWaypointPoly
    └── CartesianWaypoint / JointWaypoint / StateWaypoint
```

The converter checks both the waypoint category and its concrete native type.
This prevents an unsupported custom waypoint implementation from being
silently reduced to an incomplete ROS message.

### Move types match Tesseract 0.35.0

The supported ROS constants use the same numeric values as Tesseract:

| Meaning | ROS message | Tesseract 0.35.0 |
|---|---:|---:|
| Linear | 0 | 0 |
| Freespace | 1 | 1 |

The ROS field explicitly defaults to `1`, so a default-constructed message
still requests freespace motion, like a default-constructed native
`MoveInstruction`. Tesseract's `CIRCULAR=2` is not exposed because circular
motion is outside the current interface.

Conversion retains an explicit `switch` rather than relying on
`static_cast`. This rejects unsupported values and keeps the wire contract
independent from future changes to Tesseract's enum.

### Profile inheritance

Profile names are resolved as follows:

1. a nonempty move profile is used directly;
2. otherwise, the composite profile is inherited;
3. if both are empty, Tesseract's `DEFAULT_PROFILE_KEY` is used.

This allows a request containing only waypoints to use the server defaults.

### Cartesian poses and tolerances

Cartesian position and orientation values must be finite. A zero quaternion is
rejected, and a valid quaternion is normalized during conversion.

The ROS tolerance fields are fixed arrays and therefore default to six zeros.
When both arrays contain only zeros, they are converted to a native Cartesian
waypoint without tolerance vectors. Otherwise, all lower values must be
nonpositive and all upper values must be nonnegative.

Quaternion normalization can introduce insignificant floating-point changes,
so Cartesian round-trip tests compare orientation values with a small
tolerance rather than requiring bitwise equality.

### Joint and state validation

Joint names must be nonempty and unique. Position vectors must match the joint
count. Optional tolerance, velocity, acceleration, and effort vectors must
either be empty or match that count. All numeric values must be finite.

State waypoint time is converted between `builtin_interfaces/Time` and
Tesseract's floating-point seconds. Negative times and invalid nanosecond
values are rejected.

### Reject data that the messages cannot represent

Native-to-ROS conversion rejects unsupported or lossy cases, including:

- nonidentity TCP offsets or a selected manipulator IK solver;
- circular move instructions;
- noncanonical path profiles and per-instruction profile overrides;
- unconstrained native joint waypoints;
- unordered or empty composites;
- nested or non-move child instructions;
- composite profile overrides and user data.

Rejecting these cases makes the supported wire contract explicit instead of
silently discarding native Tesseract state.

## Example

```cpp
#include <tesseract_planning_conversions/instruction_conversions.hpp>

tesseract::command_language::CompositeInstruction native_program;
if (!tesseract_planning_conversions::fromMsg(native_program, request.program))
  return false;

tesseract_planning_instruction_msgs::msg::CompositeInstruction normalized_message;
if (!tesseract_planning_conversions::toMsg(normalized_message, native_program))
  return false;
```

Profile dictionaries use the companion header:

```cpp
#include <tesseract_planning_conversions/profile_conversions.hpp>

const auto request_profiles =
    tesseract_planning_conversions::fromMsg(request.profiles);
```

## Verification

The package builds against Tesseract 0.35.0. The instruction tests cover all
supported waypoint alternatives, explicit move-type mapping, profile
inheritance, invalid polymorphism, invalid waypoint data, unsupported moves,
and empty programs. The complete conversion test run reports 20 tests with no
errors, failures, or skipped tests.
