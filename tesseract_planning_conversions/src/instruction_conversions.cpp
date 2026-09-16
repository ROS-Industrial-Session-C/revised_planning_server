#include <tesseract_planning_conversions/instruction_conversions.hpp>

#include <tesseract_rosutils/conversions.h>
#include <tesseract_rosutils/utils.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <typeindex>
#include <unordered_set>
#include <utility>
#include <vector>

#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/instruction_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/types.h>

namespace tesseract_planning_conversions
{
namespace
{
namespace instruction_msgs = tesseract_planning_instruction_msgs::msg;
namespace command_language = tesseract::command_language;

template <std::size_t Size>
bool fromMsg(Eigen::VectorXd& output, const std::array<double, Size>& values)
{
  output.resize(static_cast<Eigen::Index>(Size));
  std::copy(values.begin(), values.end(), output.data());
  return true;
}

bool toMsg(std::vector<double>& output, const Eigen::VectorXd& values)
{
  output.resize(static_cast<std::size_t>(values.size()));
  if (!output.empty())
    std::copy_n(values.data(), values.size(), output.begin());
  return true;
}

bool validateJointNames(const std::vector<std::string>& names)
{
  if (names.empty())
    return false;

  std::unordered_set<std::string> unique_names;
  for (const auto& name : names)
  {
    if (name.empty())
      return false;
    if (!unique_names.insert(name).second)
      return false;
  }
  return true;
}

bool validateRequiredJointVector(const Eigen::VectorXd& values, std::size_t expected_size)
{
  return static_cast<std::size_t>(values.size()) == expected_size;
}

bool validateOptionalJointVector(const Eigen::VectorXd& values, std::size_t expected_size)
{
  return values.size() == 0 || static_cast<std::size_t>(values.size()) == expected_size;
}

bool validateToleranceSigns(const Eigen::VectorXd& lower, const Eigen::VectorXd& upper)
{
  return !(lower.array() > 0.0).any() && !(upper.array() < 0.0).any();
}

bool allZero(const std::array<double, 6>& values)
{
  return std::all_of(values.begin(), values.end(), [](double value) { return value == 0.0; });
}

bool toMsg(builtin_interfaces::msg::Duration& msg, double time_from_start)
{
  if (time_from_start < 0.0)
    return false;

  double whole_seconds = std::floor(time_from_start);
  std::int64_t nanoseconds = static_cast<std::int64_t>(std::llround((time_from_start - whole_seconds) * 1.0e9));
  if (nanoseconds == 1000000000)
  {
    whole_seconds += 1.0;
    nanoseconds = 0;
  }
  if (whole_seconds > static_cast<double>(std::numeric_limits<std::int32_t>::max()))
    return false;

  msg.sec = static_cast<std::int32_t>(whole_seconds);
  msg.nanosec = static_cast<std::uint32_t>(nanoseconds);
  return true;
}

bool fromMsg(double& time_from_start, const builtin_interfaces::msg::Duration& msg)
{
  if (msg.sec < 0)
    return false;
  if (msg.nanosec >= 1000000000U)
    return false;
  time_from_start = static_cast<double>(msg.sec) + static_cast<double>(msg.nanosec) * 1.0e-9;
  return true;
}

std::string resolveProfile(const std::string& profile, const std::string& inherited_profile)
{
  if (!profile.empty())
    return profile;
  if (!inherited_profile.empty())
    return inherited_profile;
  return command_language::DEFAULT_PROFILE_KEY;
}
}  // namespace

bool toMsg(instruction_msgs::ManipulatorInfo& msg, const tesseract::common::ManipulatorInfo& info)
{
  if (info.tcp_offset.index() != 1 || !std::get<1>(info.tcp_offset).isApprox(Eigen::Isometry3d::Identity()))
    return false;

  instruction_msgs::ManipulatorInfo output;
  output.manipulator = info.manipulator;
  output.working_frame = info.working_frame;
  output.tcp_frame = info.tcp_frame;
  output.manipulator_ik_solver = info.manipulator_ik_solver;
  msg = std::move(output);
  return true;
}

bool fromMsg(tesseract::common::ManipulatorInfo& info, const instruction_msgs::ManipulatorInfo& msg)
{
  tesseract::common::ManipulatorInfo output;
  output.manipulator = msg.manipulator;
  output.working_frame = msg.working_frame;
  output.tcp_frame = msg.tcp_frame;
  output.manipulator_ik_solver = msg.manipulator_ik_solver;
  info = std::move(output);
  return true;
}

bool toMsg(instruction_msgs::CartesianWaypoint& msg, const command_language::CartesianWaypoint& waypoint)
{
  const Eigen::VectorXd& lower = waypoint.getLowerTolerance();
  const Eigen::VectorXd& upper = waypoint.getUpperTolerance();
  if ((lower.size() != 0 || upper.size() != 0) && (lower.size() != 6 || upper.size() != 6))
    return false;
  if (!validateToleranceSigns(lower, upper))
    return false;

  instruction_msgs::CartesianWaypoint output;
  output.waypoint_name = waypoint.getName();
  const Eigen::Quaterniond rotation(waypoint.getTransform().linear());
  if (rotation.norm() <= std::numeric_limits<double>::epsilon())
    return false;
  if (!tesseract_rosutils::toMsg(output.transform, waypoint.getTransform()))
    return false;
  if (lower.size() == 6)
  {
    std::copy_n(lower.data(), 6, output.lower_tolerances.begin());
    std::copy_n(upper.data(), 6, output.upper_tolerances.begin());
  }
  msg = std::move(output);
  return true;
}

bool fromMsg(command_language::CartesianWaypoint& waypoint, const instruction_msgs::CartesianWaypoint& msg)
{
  const Eigen::Quaterniond rotation(
      msg.transform.orientation.w, msg.transform.orientation.x, msg.transform.orientation.y, msg.transform.orientation.z);
  if (rotation.norm() <= std::numeric_limits<double>::epsilon())
    return false;
  Eigen::Isometry3d transform;
  if (!tesseract_rosutils::fromMsg(transform, msg.transform))
    return false;
  Eigen::VectorXd lower;
  Eigen::VectorXd upper;
  if (!fromMsg(lower, msg.lower_tolerances) || !fromMsg(upper, msg.upper_tolerances))
    return false;
  if (!validateToleranceSigns(lower, upper))
    return false;

  command_language::CartesianWaypoint output = (allZero(msg.lower_tolerances) && allZero(msg.upper_tolerances)) ?
                                                   command_language::CartesianWaypoint(transform) :
                                                   command_language::CartesianWaypoint(transform, lower, upper);
  output.setName(msg.waypoint_name);
  waypoint = std::move(output);
  return true;
}

bool toMsg(instruction_msgs::JointWaypoint& msg, const command_language::JointWaypoint& waypoint)
{
  const auto& names = waypoint.getNames();
  const auto expected_size = names.size();
  if (!validateJointNames(names) || !validateRequiredJointVector(waypoint.getPosition(), expected_size) ||
      !validateOptionalJointVector(waypoint.getLowerTolerance(), expected_size) ||
      !validateOptionalJointVector(waypoint.getUpperTolerance(), expected_size))
    return false;
  if (waypoint.getLowerTolerance().size() != waypoint.getUpperTolerance().size())
    return false;
  if (!validateToleranceSigns(waypoint.getLowerTolerance(), waypoint.getUpperTolerance()))
    return false;
  if (!waypoint.isConstrained())
    return false;

  instruction_msgs::JointWaypoint output;
  output.waypoint_name = waypoint.getName();
  output.joint_names = names;
  if (!toMsg(output.position, waypoint.getPosition()) ||
      !toMsg(output.lower_tolerance, waypoint.getLowerTolerance()) ||
      !toMsg(output.upper_tolerance, waypoint.getUpperTolerance()))
    return false;
  msg = std::move(output);
  return true;
}

bool fromMsg(command_language::JointWaypoint& waypoint, const instruction_msgs::JointWaypoint& msg)
{
  if (!validateJointNames(msg.joint_names))
    return false;
  const auto expected_size = msg.joint_names.size();
  const Eigen::VectorXd position = tesseract_rosutils::toEigen(msg.position);
  const Eigen::VectorXd lower = tesseract_rosutils::toEigen(msg.lower_tolerance);
  const Eigen::VectorXd upper = tesseract_rosutils::toEigen(msg.upper_tolerance);
  if (!validateRequiredJointVector(position, expected_size) || !validateOptionalJointVector(lower, expected_size) ||
      !validateOptionalJointVector(upper, expected_size))
    return false;
  if (lower.size() != upper.size())
    return false;
  if (!validateToleranceSigns(lower, upper))
    return false;

  command_language::JointWaypoint output =
      lower.size() == 0 ? command_language::JointWaypoint(msg.joint_names, position) :
                          command_language::JointWaypoint(msg.joint_names, position, lower, upper);
  output.setName(msg.waypoint_name);
  waypoint = std::move(output);
  return true;
}

bool toMsg(instruction_msgs::StateWaypoint& msg, const command_language::StateWaypoint& waypoint)
{
  const auto& names = waypoint.getNames();
  const auto expected_size = names.size();
  if (!validateJointNames(names) || !validateRequiredJointVector(waypoint.getPosition(), expected_size) ||
      !validateOptionalJointVector(waypoint.getVelocity(), expected_size) ||
      !validateOptionalJointVector(waypoint.getAcceleration(), expected_size) ||
      !validateOptionalJointVector(waypoint.getEffort(), expected_size))
    return false;

  instruction_msgs::StateWaypoint output;
  output.waypoint_name = waypoint.getName();
  output.joint_names = names;
  if (!toMsg(output.time_from_start, waypoint.getTime()) || !toMsg(output.position, waypoint.getPosition()) ||
      !toMsg(output.velocity, waypoint.getVelocity()) || !toMsg(output.acceleration, waypoint.getAcceleration()) ||
      !toMsg(output.effort, waypoint.getEffort()))
    return false;
  msg = std::move(output);
  return true;
}

bool fromMsg(command_language::StateWaypoint& waypoint, const instruction_msgs::StateWaypoint& msg)
{
  if (!validateJointNames(msg.joint_names))
    return false;
  const auto expected_size = msg.joint_names.size();
  const Eigen::VectorXd position = tesseract_rosutils::toEigen(msg.position);
  const Eigen::VectorXd velocity = tesseract_rosutils::toEigen(msg.velocity);
  const Eigen::VectorXd acceleration = tesseract_rosutils::toEigen(msg.acceleration);
  const Eigen::VectorXd effort = tesseract_rosutils::toEigen(msg.effort);
  if (!validateRequiredJointVector(position, expected_size) || !validateOptionalJointVector(velocity, expected_size) ||
      !validateOptionalJointVector(acceleration, expected_size) ||
      !validateOptionalJointVector(effort, expected_size))
    return false;
  double time_from_start;
  if (!fromMsg(time_from_start, msg.time_from_start))
    return false;

  command_language::StateWaypoint output(msg.joint_names, position);
  output.setName(msg.waypoint_name);
  output.setVelocity(velocity);
  output.setAcceleration(acceleration);
  output.setEffort(effort);
  output.setTime(time_from_start);
  waypoint = std::move(output);
  return true;
}

bool toMsg(instruction_msgs::WaypointPoly& msg, const command_language::WaypointPoly& waypoint)
{
  if (waypoint.isNull())
    return false;

  instruction_msgs::WaypointPoly output;
  if (waypoint.isCartesianWaypoint())
  {
    const auto& poly = waypoint.as<command_language::CartesianWaypointPoly>();
    if (poly.getType() != typeid(command_language::CartesianWaypoint))
      return false;
    instruction_msgs::CartesianWaypoint converted;
    if (!toMsg(converted, poly.as<command_language::CartesianWaypoint>()))
      return false;
    output.cartesian.push_back(std::move(converted));
  }
  else if (waypoint.isJointWaypoint())
  {
    const auto& poly = waypoint.as<command_language::JointWaypointPoly>();
    if (poly.getType() != typeid(command_language::JointWaypoint))
      return false;
    instruction_msgs::JointWaypoint converted;
    if (!toMsg(converted, poly.as<command_language::JointWaypoint>()))
      return false;
    output.joint.push_back(std::move(converted));
  }
  else if (waypoint.isStateWaypoint())
  {
    const auto& poly = waypoint.as<command_language::StateWaypointPoly>();
    if (poly.getType() != typeid(command_language::StateWaypoint))
      return false;
    instruction_msgs::StateWaypoint converted;
    if (!toMsg(converted, poly.as<command_language::StateWaypoint>()))
      return false;
    output.state.push_back(std::move(converted));
  }
  else
  {
    return false;
  }
  msg = std::move(output);
  return true;
}

bool fromMsg(command_language::WaypointPoly& waypoint, const instruction_msgs::WaypointPoly& msg)
{
  const std::size_t alternative_count = msg.cartesian.size() + msg.joint.size() + msg.state.size();
  if (alternative_count != 1)
    return false;

  if (!msg.cartesian.empty())
  {
    command_language::CartesianWaypoint converted;
    if (!fromMsg(converted, msg.cartesian.front()))
      return false;
    waypoint = command_language::WaypointPoly(std::move(converted));
    return true;
  }
  if (!msg.joint.empty())
  {
    command_language::JointWaypoint converted;
    if (!fromMsg(converted, msg.joint.front()))
      return false;
    waypoint = command_language::WaypointPoly(std::move(converted));
    return true;
  }

  command_language::StateWaypoint converted;
  if (!fromMsg(converted, msg.state.front()))
    return false;
  waypoint = command_language::WaypointPoly(std::move(converted));
  return true;
}

bool toMsg(instruction_msgs::MoveInstruction& msg, const command_language::MoveInstructionPoly& instruction)
{
  if (instruction.isNull())
    return false;
  if (!instruction.getProfileOverrides().empty() || !instruction.getPathProfileOverrides().empty())
    return false;

  instruction_msgs::MoveInstruction output;
  switch (instruction.getMoveType())
  {
    case command_language::MoveInstructionType::FREESPACE:
      output.move_type = instruction_msgs::MoveInstruction::FREESPACE;
      if (!instruction.getPathProfile().empty())
        return false;
      break;
    case command_language::MoveInstructionType::LINEAR:
      output.move_type = instruction_msgs::MoveInstruction::LINEAR;
      if (instruction.getPathProfile() != instruction.getProfile())
        return false;
      break;
    default:
      return false;
  }

  if (!toMsg(output.waypoint, instruction.getWaypoint()) ||
      !toMsg(output.manipulator_info, instruction.getManipulatorInfo()))
    return false;
  output.profile = instruction.getProfile();
  msg = std::move(output);
  return true;
}

bool fromMsg(command_language::MoveInstructionPoly& instruction,
             const instruction_msgs::MoveInstruction& msg,
             const std::string& inherited_profile)
{
  command_language::MoveInstructionType move_type;
  switch (msg.move_type)
  {
    case instruction_msgs::MoveInstruction::FREESPACE:
      move_type = command_language::MoveInstructionType::FREESPACE;
      break;
    case instruction_msgs::MoveInstruction::LINEAR:
      move_type = command_language::MoveInstructionType::LINEAR;
      break;
    default:
      return false;
  }

  command_language::WaypointPoly waypoint;
  tesseract::common::ManipulatorInfo manipulator_info;
  if (!fromMsg(waypoint, msg.waypoint) || !fromMsg(manipulator_info, msg.manipulator_info))
    return false;

  command_language::MoveInstruction output(
      waypoint, move_type, resolveProfile(msg.profile, inherited_profile), manipulator_info);
  instruction = command_language::MoveInstructionPoly(std::move(output));
  return true;
}

bool toMsg(instruction_msgs::CompositeInstruction& msg, const command_language::CompositeInstruction& instruction)
{
  if (instruction.empty())
    return false;
  if (instruction.getOrder() != command_language::CompositeInstructionOrder::ORDERED)
    return false;
  if (!instruction.getProfileOverrides().empty())
    return false;
  if (!instruction.getUserData().empty())
    return false;

  instruction_msgs::CompositeInstruction output;
  output.profile = instruction.getProfile();
  if (!toMsg(output.manipulator_info, instruction.getManipulatorInfo()))
    return false;
  output.instructions.reserve(instruction.size());
  for (const auto& child : instruction)
  {
    if (!child.isMoveInstruction())
      return false;
    instruction_msgs::MoveInstruction converted;
    if (!toMsg(converted, child.as<command_language::MoveInstructionPoly>()))
      return false;
    output.instructions.push_back(std::move(converted));
  }
  msg = std::move(output);
  return true;
}

bool fromMsg(command_language::CompositeInstruction& instruction, const instruction_msgs::CompositeInstruction& msg)
{
  if (msg.instructions.empty())
    return false;

  const std::string profile = resolveProfile(msg.profile, "");
  tesseract::common::ManipulatorInfo manipulator_info;
  if (!fromMsg(manipulator_info, msg.manipulator_info))
    return false;
  command_language::CompositeInstruction output(
      profile, manipulator_info, command_language::CompositeInstructionOrder::ORDERED);
  output.reserve(msg.instructions.size());
  for (const auto& child : msg.instructions)
  {
    command_language::MoveInstructionPoly converted;
    if (!fromMsg(converted, child, profile))
      return false;
    output.emplace_back(std::move(converted));
  }
  instruction = std::move(output);
  return true;
}
}  // namespace tesseract_planning_conversions
