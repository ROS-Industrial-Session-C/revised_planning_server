# Tesseract Planning Conversions

This package converts between the typed ROS 2 planning messages and native
Tesseract planning objects. It belongs on the server side because its public
API includes Tesseract C++ types; ROS clients need only the message packages.

Both conversion directions are provided:

- `fromMsg()`: typed ROS message to a native Tesseract object;
- `toMsg()`: native Tesseract object to a typed ROS message.

Invalid or unrepresentable input throws `std::invalid_argument` before the
planning pipeline is started.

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

const auto native_program =
    tesseract_planning_conversions::fromMsg(request.program);

const auto normalized_message =
    tesseract_planning_conversions::toMsg(native_program);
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

