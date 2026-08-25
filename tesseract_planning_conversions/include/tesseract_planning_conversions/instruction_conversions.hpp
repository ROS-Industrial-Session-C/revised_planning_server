#ifndef TESSERACT_PLANNING_CONVERSIONS__INSTRUCTION_CONVERSIONS_HPP_
#define TESSERACT_PLANNING_CONVERSIONS__INSTRUCTION_CONVERSIONS_HPP_

/**
 * @file instruction_conversions.hpp
 * @brief Converts the supported structured planning instructions between ROS 2
 * and Tesseract.
 *
 * The ROS interface intentionally represents a closed subset of Tesseract's
 * command language. Conversion validates that exactly one supported
 * polymorphic alternative is present and returns false when data cannot be
 * represented safely.
 */

#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/common/manipulator_info.h>

#include <tesseract_planning_instruction_msgs/msg/cartesian_waypoint.hpp>
#include <tesseract_planning_instruction_msgs/msg/composite_instruction.hpp>
#include <tesseract_planning_instruction_msgs/msg/joint_waypoint.hpp>
#include <tesseract_planning_instruction_msgs/msg/manipulator_info.hpp>
#include <tesseract_planning_instruction_msgs/msg/move_instruction.hpp>
#include <tesseract_planning_instruction_msgs/msg/state_waypoint.hpp>
#include <tesseract_planning_instruction_msgs/msg/waypoint_poly.hpp>

#include <tesseract_planning_conversions/visibility_control.hpp>

namespace tesseract_planning_conversions
{
/// Convert the representable fields of native manipulator information to ROS.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(tesseract_planning_instruction_msgs::msg::ManipulatorInfo& msg,
           const tesseract::common::ManipulatorInfo& info);

/// Convert ROS manipulator information to its native Tesseract representation.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool fromMsg(tesseract::common::ManipulatorInfo& info,
             const tesseract_planning_instruction_msgs::msg::ManipulatorInfo& msg);

/// Convert a native Cartesian waypoint to its typed ROS representation.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(tesseract_planning_instruction_msgs::msg::CartesianWaypoint& msg,
           const tesseract::command_language::CartesianWaypoint& waypoint);

/// Convert and validate a typed ROS Cartesian waypoint.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool fromMsg(tesseract::command_language::CartesianWaypoint& waypoint,
             const tesseract_planning_instruction_msgs::msg::CartesianWaypoint& msg);

/// Convert a native joint waypoint to its typed ROS representation.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(tesseract_planning_instruction_msgs::msg::JointWaypoint& msg,
           const tesseract::command_language::JointWaypoint& waypoint);

/// Convert and validate a typed ROS joint waypoint.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool fromMsg(tesseract::command_language::JointWaypoint& waypoint,
             const tesseract_planning_instruction_msgs::msg::JointWaypoint& msg);

/// Convert a native state waypoint to its typed ROS representation.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(tesseract_planning_instruction_msgs::msg::StateWaypoint& msg,
           const tesseract::command_language::StateWaypoint& waypoint);

/// Convert and validate a typed ROS state waypoint.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool fromMsg(tesseract::command_language::StateWaypoint& waypoint,
             const tesseract_planning_instruction_msgs::msg::StateWaypoint& msg);

/**
 * @brief Convert a supported native waypoint to the ROS closed union.
 * @return True on success, false if the concrete waypoint type is unsupported.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(tesseract_planning_instruction_msgs::msg::WaypointPoly& msg,
           const tesseract::command_language::WaypointPoly& waypoint);

/**
 * @brief Convert the ROS waypoint closed union to Tesseract.
 * @return True on success, false unless exactly one waypoint alternative is populated.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool fromMsg(tesseract::command_language::WaypointPoly& waypoint,
             const tesseract_planning_instruction_msgs::msg::WaypointPoly& msg);

/**
 * @brief Convert a supported native move instruction to ROS.
 * @return True on success, false for unsupported move types or unrepresentable path/profile overrides.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(tesseract_planning_instruction_msgs::msg::MoveInstruction& msg,
           const tesseract::command_language::MoveInstructionPoly& instruction);

/**
 * @brief Convert a ROS move instruction to Tesseract.
 *
 * If the message profile is empty, inherited_profile is used. An empty
 * inherited profile resolves to Tesseract's DEFAULT profile.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool fromMsg(tesseract::command_language::MoveInstructionPoly& instruction,
             const tesseract_planning_instruction_msgs::msg::MoveInstruction& msg,
             const std::string& inherited_profile = "");

/**
 * @brief Convert a flat ordered native composite to ROS.
 * @return True on success, false for nested or otherwise unsupported instructions.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(tesseract_planning_instruction_msgs::msg::CompositeInstruction& msg,
           const tesseract::command_language::CompositeInstruction& instruction);

/**
 * @brief Convert a nonempty flat ROS composite program to Tesseract.
 * @return True on success, false if the program or one of its instructions is invalid.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool fromMsg(tesseract::command_language::CompositeInstruction& instruction,
             const tesseract_planning_instruction_msgs::msg::CompositeInstruction& msg);
}  // namespace tesseract_planning_conversions

#endif  // TESSERACT_PLANNING_CONVERSIONS__INSTRUCTION_CONVERSIONS_HPP_
