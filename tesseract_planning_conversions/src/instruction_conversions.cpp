#include <tesseract_planning_conversions/instruction_conversions.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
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

void requireFinite(double value, const std::string& field)
{
  if (!std::isfinite(value))
    throw std::invalid_argument(field + " must be finite");
}

template <typename Container>
void requireFinite(const Container& values, const std::string& field)
{
  for (const double value : values)
    requireFinite(value, field);
}

Eigen::VectorXd toEigenVector(const std::vector<double>& values, const std::string& field)
{
  requireFinite(values, field);
  Eigen::VectorXd output(static_cast<Eigen::Index>(values.size()));
  if (!values.empty())
    std::copy(values.begin(), values.end(), output.data());
  return output;
}

template <std::size_t Size>
Eigen::VectorXd toEigenVector(const std::array<double, Size>& values, const std::string& field)
{
  requireFinite(values, field);
  Eigen::VectorXd output(static_cast<Eigen::Index>(Size));
  std::copy(values.begin(), values.end(), output.data());
  return output;
}

std::vector<double> toStdVector(const Eigen::VectorXd& values, const std::string& field)
{
  requireFinite(values, field);
  std::vector<double> output(static_cast<std::size_t>(values.size()));
  if (!output.empty())
    std::copy_n(values.data(), values.size(), output.begin());
  return output;
}

void validateJointNames(const std::vector<std::string>& names, const std::string& field)
{
  if (names.empty())
    throw std::invalid_argument(field + " must not be empty");

  std::unordered_set<std::string> unique_names;
  for (const auto& name : names)
  {
    if (name.empty())
      throw std::invalid_argument(field + " must not contain empty names");
    if (!unique_names.insert(name).second)
      throw std::invalid_argument(field + " must contain unique names");
  }
}

void validateRequiredJointVector(const Eigen::VectorXd& values, std::size_t expected_size, const std::string& field)
{
  requireFinite(values, field);
  if (static_cast<std::size_t>(values.size()) != expected_size)
    throw std::invalid_argument(field + " size must match joint_names");
}

void validateOptionalJointVector(const Eigen::VectorXd& values, std::size_t expected_size, const std::string& field)
{
  requireFinite(values, field);
  if (values.size() != 0 && static_cast<std::size_t>(values.size()) != expected_size)
    throw std::invalid_argument(field + " must be empty or match joint_names");
}

void validateToleranceSigns(const Eigen::VectorXd& lower, const Eigen::VectorXd& upper, const std::string& field)
{
  if ((lower.array() > 0.0).any())
    throw std::invalid_argument(field + ".lower must contain values <= 0");
  if ((upper.array() < 0.0).any())
    throw std::invalid_argument(field + ".upper must contain values >= 0");
}

bool allZero(const std::array<double, 6>& values)
{
  return std::all_of(values.begin(), values.end(), [](double value) { return value == 0.0; });
}

Eigen::Isometry3d poseFromMsg(const geometry_msgs::msg::Pose& msg)
{
  const std::array<double, 7> values{ msg.position.x,    msg.position.y,    msg.position.z,   msg.orientation.x,
                                      msg.orientation.y, msg.orientation.z, msg.orientation.w };
  requireFinite(values, "CartesianWaypoint.transform");

  Eigen::Quaterniond rotation(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
  if (rotation.norm() <= std::numeric_limits<double>::epsilon())
    throw std::invalid_argument("CartesianWaypoint.transform orientation must be nonzero");
  rotation.normalize();

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = Eigen::Vector3d(msg.position.x, msg.position.y, msg.position.z);
  transform.linear() = rotation.toRotationMatrix();
  return transform;
}

geometry_msgs::msg::Pose poseToMsg(const Eigen::Isometry3d& transform)
{
  if (!transform.matrix().allFinite())
    throw std::invalid_argument("CartesianWaypoint.transform must be finite");

  Eigen::Quaterniond rotation(transform.linear());
  if (rotation.norm() <= std::numeric_limits<double>::epsilon())
    throw std::invalid_argument("CartesianWaypoint.transform rotation must be nonzero");
  rotation.normalize();

  geometry_msgs::msg::Pose msg;
  msg.position.x = transform.translation().x();
  msg.position.y = transform.translation().y();
  msg.position.z = transform.translation().z();
  msg.orientation.x = rotation.x();
  msg.orientation.y = rotation.y();
  msg.orientation.z = rotation.z();
  msg.orientation.w = rotation.w();
  return msg;
}

builtin_interfaces::msg::Time timeToMsg(double time)
{
  requireFinite(time, "StateWaypoint.time");
  if (time < 0.0)
    throw std::invalid_argument("StateWaypoint.time must not be negative");

  double whole_seconds = std::floor(time);
  std::int64_t nanoseconds = static_cast<std::int64_t>(std::llround((time - whole_seconds) * 1.0e9));
  if (nanoseconds == 1000000000)
  {
    whole_seconds += 1.0;
    nanoseconds = 0;
  }
  if (whole_seconds > static_cast<double>(std::numeric_limits<std::int32_t>::max()))
    throw std::invalid_argument("StateWaypoint.time exceeds builtin_interfaces/Time range");

  builtin_interfaces::msg::Time msg;
  msg.sec = static_cast<std::int32_t>(whole_seconds);
  msg.nanosec = static_cast<std::uint32_t>(nanoseconds);
  return msg;
}

double timeFromMsg(const builtin_interfaces::msg::Time& msg)
{
  if (msg.sec < 0)
    throw std::invalid_argument("StateWaypoint.time must not be negative");
  if (msg.nanosec >= 1000000000U)
    throw std::invalid_argument("StateWaypoint.time.nanosec must be less than 1000000000");
  return static_cast<double>(msg.sec) + static_cast<double>(msg.nanosec) * 1.0e-9;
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

instruction_msgs::ManipulatorInfo toMsg(const tesseract::common::ManipulatorInfo& info)
{
  if (!info.manipulator_ik_solver.empty())
    throw std::invalid_argument("ManipulatorInfo.manipulator_ik_solver is not "
                                "represented by the ROS message");
  if (info.tcp_offset.index() != 1 || !std::get<1>(info.tcp_offset).isApprox(Eigen::Isometry3d::Identity()))
    throw std::invalid_argument("ManipulatorInfo.tcp_offset is not represented by the ROS message");

  instruction_msgs::ManipulatorInfo msg;
  msg.manipulator = info.manipulator;
  msg.working_frame = info.working_frame;
  msg.tcp_frame = info.tcp_frame;
  return msg;
}

tesseract::common::ManipulatorInfo fromMsg(const instruction_msgs::ManipulatorInfo& msg)
{
  tesseract::common::ManipulatorInfo info;
  info.manipulator = msg.manipulator;
  info.working_frame = msg.working_frame;
  info.tcp_frame = msg.tcp_frame;
  return info;
}

instruction_msgs::CartesianWaypoint toMsg(const command_language::CartesianWaypoint& waypoint)
{
  const Eigen::VectorXd& lower = waypoint.getLowerTolerance();
  const Eigen::VectorXd& upper = waypoint.getUpperTolerance();
  requireFinite(lower, "CartesianWaypoint.lower_tolerances");
  requireFinite(upper, "CartesianWaypoint.upper_tolerances");
  if ((lower.size() != 0 || upper.size() != 0) && (lower.size() != 6 || upper.size() != 6))
    throw std::invalid_argument("CartesianWaypoint tolerances must both be "
                                "empty or contain six values");
  validateToleranceSigns(lower, upper, "CartesianWaypoint.tolerances");

  instruction_msgs::CartesianWaypoint msg;
  msg.waypoint_name = waypoint.getName();
  msg.transform = poseToMsg(waypoint.getTransform());
  if (lower.size() == 6)
  {
    std::copy_n(lower.data(), 6, msg.lower_tolerances.begin());
    std::copy_n(upper.data(), 6, msg.upper_tolerances.begin());
  }
  return msg;
}

command_language::CartesianWaypoint fromMsg(const instruction_msgs::CartesianWaypoint& msg)
{
  const Eigen::Isometry3d transform = poseFromMsg(msg.transform);
  const Eigen::VectorXd lower = toEigenVector(msg.lower_tolerances, "CartesianWaypoint.lower_tolerances");
  const Eigen::VectorXd upper = toEigenVector(msg.upper_tolerances, "CartesianWaypoint.upper_tolerances");
  validateToleranceSigns(lower, upper, "CartesianWaypoint.tolerances");

  command_language::CartesianWaypoint waypoint = (allZero(msg.lower_tolerances) && allZero(msg.upper_tolerances)) ?
                                                     command_language::CartesianWaypoint(transform) :
                                                     command_language::CartesianWaypoint(transform, lower, upper);
  waypoint.setName(msg.waypoint_name);
  return waypoint;
}

instruction_msgs::JointWaypoint toMsg(const command_language::JointWaypoint& waypoint)
{
  const auto& names = waypoint.getNames();
  const auto expected_size = names.size();
  validateJointNames(names, "JointWaypoint.joint_names");
  validateRequiredJointVector(waypoint.getPosition(), expected_size, "JointWaypoint.position");
  validateOptionalJointVector(waypoint.getLowerTolerance(), expected_size, "JointWaypoint.lower_tolerance");
  validateOptionalJointVector(waypoint.getUpperTolerance(), expected_size, "JointWaypoint.upper_tolerance");
  if (waypoint.getLowerTolerance().size() != waypoint.getUpperTolerance().size())
    throw std::invalid_argument("JointWaypoint tolerances must both be empty or match joint_names");
  validateToleranceSigns(waypoint.getLowerTolerance(), waypoint.getUpperTolerance(), "JointWaypoint.tolerance");
  if (!waypoint.isConstrained())
    throw std::invalid_argument("Unconstrained native JointWaypoint is not "
                                "represented by the ROS message");

  instruction_msgs::JointWaypoint msg;
  msg.waypoint_name = waypoint.getName();
  msg.joint_names = names;
  msg.position = toStdVector(waypoint.getPosition(), "JointWaypoint.position");
  msg.lower_tolerance = toStdVector(waypoint.getLowerTolerance(), "JointWaypoint.lower_tolerance");
  msg.upper_tolerance = toStdVector(waypoint.getUpperTolerance(), "JointWaypoint.upper_tolerance");
  return msg;
}

command_language::JointWaypoint fromMsg(const instruction_msgs::JointWaypoint& msg)
{
  validateJointNames(msg.joint_names, "JointWaypoint.joint_names");
  const auto expected_size = msg.joint_names.size();
  const Eigen::VectorXd position = toEigenVector(msg.position, "JointWaypoint.position");
  const Eigen::VectorXd lower = toEigenVector(msg.lower_tolerance, "JointWaypoint.lower_tolerance");
  const Eigen::VectorXd upper = toEigenVector(msg.upper_tolerance, "JointWaypoint.upper_tolerance");
  validateRequiredJointVector(position, expected_size, "JointWaypoint.position");
  validateOptionalJointVector(lower, expected_size, "JointWaypoint.lower_tolerance");
  validateOptionalJointVector(upper, expected_size, "JointWaypoint.upper_tolerance");
  if (lower.size() != upper.size())
    throw std::invalid_argument("JointWaypoint tolerances must both be empty or match joint_names");
  validateToleranceSigns(lower, upper, "JointWaypoint.tolerance");

  command_language::JointWaypoint waypoint =
      lower.size() == 0 ? command_language::JointWaypoint(msg.joint_names, position) :
                          command_language::JointWaypoint(msg.joint_names, position, lower, upper);
  waypoint.setName(msg.waypoint_name);
  return waypoint;
}

instruction_msgs::StateWaypoint toMsg(const command_language::StateWaypoint& waypoint)
{
  const auto& names = waypoint.getNames();
  const auto expected_size = names.size();
  validateJointNames(names, "StateWaypoint.joint_names");
  validateRequiredJointVector(waypoint.getPosition(), expected_size, "StateWaypoint.position");
  validateOptionalJointVector(waypoint.getVelocity(), expected_size, "StateWaypoint.velocity");
  validateOptionalJointVector(waypoint.getAcceleration(), expected_size, "StateWaypoint.acceleration");
  validateOptionalJointVector(waypoint.getEffort(), expected_size, "StateWaypoint.effort");

  instruction_msgs::StateWaypoint msg;
  msg.waypoint_name = waypoint.getName();
  msg.time = timeToMsg(waypoint.getTime());
  msg.joint_names = names;
  msg.position = toStdVector(waypoint.getPosition(), "StateWaypoint.position");
  msg.velocity = toStdVector(waypoint.getVelocity(), "StateWaypoint.velocity");
  msg.acceleration = toStdVector(waypoint.getAcceleration(), "StateWaypoint.acceleration");
  msg.effort = toStdVector(waypoint.getEffort(), "StateWaypoint.effort");
  return msg;
}

command_language::StateWaypoint fromMsg(const instruction_msgs::StateWaypoint& msg)
{
  validateJointNames(msg.joint_names, "StateWaypoint.joint_names");
  const auto expected_size = msg.joint_names.size();
  const Eigen::VectorXd position = toEigenVector(msg.position, "StateWaypoint.position");
  const Eigen::VectorXd velocity = toEigenVector(msg.velocity, "StateWaypoint.velocity");
  const Eigen::VectorXd acceleration = toEigenVector(msg.acceleration, "StateWaypoint.acceleration");
  const Eigen::VectorXd effort = toEigenVector(msg.effort, "StateWaypoint.effort");
  validateRequiredJointVector(position, expected_size, "StateWaypoint.position");
  validateOptionalJointVector(velocity, expected_size, "StateWaypoint.velocity");
  validateOptionalJointVector(acceleration, expected_size, "StateWaypoint.acceleration");
  validateOptionalJointVector(effort, expected_size, "StateWaypoint.effort");

  command_language::StateWaypoint waypoint(msg.joint_names, position);
  waypoint.setName(msg.waypoint_name);
  waypoint.setVelocity(velocity);
  waypoint.setAcceleration(acceleration);
  waypoint.setEffort(effort);
  waypoint.setTime(timeFromMsg(msg.time));
  return waypoint;
}

instruction_msgs::WaypointPoly toMsg(const command_language::WaypointPoly& waypoint)
{
  if (waypoint.isNull())
    throw std::invalid_argument("WaypointPoly must not be null");

  instruction_msgs::WaypointPoly msg;
  if (waypoint.isCartesianWaypoint())
  {
    const auto& poly = waypoint.as<command_language::CartesianWaypointPoly>();
    if (poly.getType() != typeid(command_language::CartesianWaypoint))
      throw std::invalid_argument("Unsupported concrete Tesseract Cartesian waypoint type");
    msg.cartesian.push_back(toMsg(poly.as<command_language::CartesianWaypoint>()));
  }
  else if (waypoint.isJointWaypoint())
  {
    const auto& poly = waypoint.as<command_language::JointWaypointPoly>();
    if (poly.getType() != typeid(command_language::JointWaypoint))
      throw std::invalid_argument("Unsupported concrete Tesseract joint waypoint type");
    msg.joint.push_back(toMsg(poly.as<command_language::JointWaypoint>()));
  }
  else if (waypoint.isStateWaypoint())
  {
    const auto& poly = waypoint.as<command_language::StateWaypointPoly>();
    if (poly.getType() != typeid(command_language::StateWaypoint))
      throw std::invalid_argument("Unsupported concrete Tesseract state waypoint type");
    msg.state.push_back(toMsg(poly.as<command_language::StateWaypoint>()));
  }
  else
  {
    throw std::invalid_argument("Unsupported Tesseract waypoint category");
  }
  return msg;
}

command_language::WaypointPoly fromMsg(const instruction_msgs::WaypointPoly& msg)
{
  const std::size_t alternative_count = msg.cartesian.size() + msg.joint.size() + msg.state.size();
  if (alternative_count != 1)
    throw std::invalid_argument("WaypointPoly must contain exactly one waypoint alternative");

  if (!msg.cartesian.empty())
    return command_language::WaypointPoly(fromMsg(msg.cartesian.front()));
  if (!msg.joint.empty())
    return command_language::WaypointPoly(fromMsg(msg.joint.front()));
  return command_language::WaypointPoly(fromMsg(msg.state.front()));
}

instruction_msgs::MoveInstruction toMsg(const command_language::MoveInstructionPoly& instruction)
{
  if (instruction.isNull())
    throw std::invalid_argument("MoveInstruction must not be null");
  if (!instruction.getProfileOverrides().empty() || !instruction.getPathProfileOverrides().empty())
    throw std::invalid_argument("MoveInstruction profile overrides are not "
                                "represented by the ROS message");

  instruction_msgs::MoveInstruction msg;
  switch (instruction.getMoveType())
  {
    case command_language::MoveInstructionType::FREESPACE:
      msg.move_type = instruction_msgs::MoveInstruction::FREESPACE;
      if (!instruction.getPathProfile().empty())
        throw std::invalid_argument("Freespace MoveInstruction path_profile is "
                                    "not represented by the ROS message");
      break;
    case command_language::MoveInstructionType::LINEAR:
      msg.move_type = instruction_msgs::MoveInstruction::LINEAR;
      if (instruction.getPathProfile() != instruction.getProfile())
        throw std::invalid_argument("Linear MoveInstruction has a path_profile "
                                    "that cannot be represented");
      break;
    default:
      throw std::invalid_argument("Unsupported native MoveInstructionType");
  }

  msg.waypoint = toMsg(instruction.getWaypoint());
  msg.manipulator_info = toMsg(instruction.getManipulatorInfo());
  msg.profile = instruction.getProfile();
  return msg;
}

command_language::MoveInstructionPoly fromMsg(const instruction_msgs::MoveInstruction& msg,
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
      throw std::invalid_argument("Unknown MoveInstruction.move_type: " + std::to_string(msg.move_type));
  }

  command_language::MoveInstruction instruction(
      fromMsg(msg.waypoint), move_type, resolveProfile(msg.profile, inherited_profile), fromMsg(msg.manipulator_info));
  return command_language::MoveInstructionPoly(instruction);
}

instruction_msgs::CompositeInstruction toMsg(const command_language::CompositeInstruction& instruction)
{
  if (instruction.empty())
    throw std::invalid_argument("CompositeInstruction must contain at least one instruction");
  if (instruction.getOrder() != command_language::CompositeInstructionOrder::ORDERED)
    throw std::invalid_argument("Only ordered CompositeInstruction programs "
                                "are represented by the ROS message");
  if (!instruction.getProfileOverrides().empty())
    throw std::invalid_argument("CompositeInstruction profile overrides are "
                                "not represented by the ROS message");
  if (!instruction.getUserData().empty())
    throw std::invalid_argument("CompositeInstruction user data is not represented by the ROS message");

  instruction_msgs::CompositeInstruction msg;
  msg.profile = instruction.getProfile();
  msg.manipulator_info = toMsg(instruction.getManipulatorInfo());
  msg.instructions.reserve(instruction.size());
  for (const auto& child : instruction)
  {
    if (!child.isMoveInstruction())
      throw std::invalid_argument("CompositeInstruction may contain only MoveInstruction elements");
    msg.instructions.push_back(toMsg(child.as<command_language::MoveInstructionPoly>()));
  }
  return msg;
}

command_language::CompositeInstruction fromMsg(const instruction_msgs::CompositeInstruction& msg)
{
  if (msg.instructions.empty())
    throw std::invalid_argument("CompositeInstruction.instructions must not be empty");

  const std::string profile = resolveProfile(msg.profile, "");
  command_language::CompositeInstruction instruction(
      profile, fromMsg(msg.manipulator_info), command_language::CompositeInstructionOrder::ORDERED);
  instruction.reserve(msg.instructions.size());
  for (const auto& child : msg.instructions)
    instruction.emplace_back(fromMsg(child, profile));
  return instruction;
}
}  // namespace tesseract_planning_conversions
