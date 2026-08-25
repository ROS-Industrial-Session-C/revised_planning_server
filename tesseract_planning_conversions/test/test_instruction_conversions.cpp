#include <gtest/gtest.h>

#include <cstdint>

#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/types.h>

#include <tesseract_planning_conversions/instruction_conversions.hpp>
#include <tesseract_planning_conversions/cpp_ros_conversion.h>

namespace
{
namespace instruction_msgs = tesseract_planning_instruction_msgs::msg;
namespace command_language = tesseract::command_language;

instruction_msgs::CartesianWaypoint makeCartesianWaypoint()
{
  instruction_msgs::CartesianWaypoint msg;
  msg.waypoint_name = "cartesian";
  msg.transform.position.x = 0.4;
  msg.transform.position.y = -0.2;
  msg.transform.position.z = 0.7;
  msg.transform.orientation.z = 0.3826834323650898;
  msg.transform.orientation.w = 0.9238795325112867;
  msg.lower_tolerances = { -0.01, -0.02, -0.03, -0.1, -0.2, -0.3 };
  msg.upper_tolerances = { 0.01, 0.02, 0.03, 0.1, 0.2, 0.3 };
  return msg;
}

instruction_msgs::JointWaypoint makeJointWaypoint()
{
  instruction_msgs::JointWaypoint msg;
  msg.waypoint_name = "joint";
  msg.joint_names = { "joint_1", "joint_2" };
  msg.position = { 0.5, -0.25 };
  msg.lower_tolerance = { -0.1, -0.2 };
  msg.upper_tolerance = { 0.1, 0.2 };
  return msg;
}

instruction_msgs::StateWaypoint makeStateWaypoint()
{
  instruction_msgs::StateWaypoint msg;
  msg.waypoint_name = "state";
  msg.time_from_start.sec = 2;
  msg.time_from_start.nanosec = 250000000;
  msg.joint_names = { "joint_1", "joint_2" };
  msg.position = { 0.1, 0.2 };
  msg.velocity = { 0.3, 0.4 };
  msg.acceleration = { 0.5, 0.6 };
  msg.effort = { 0.7, 0.8 };
  return msg;
}

instruction_msgs::MoveInstruction makeJointMove(std::uint8_t move_type)
{
  instruction_msgs::MoveInstruction msg;
  msg.move_type = move_type;
  msg.waypoint.joint.push_back(makeJointWaypoint());
  return msg;
}
}  // namespace

TEST(CppRosInstructionConversions, PreservesStateWaypointTimeFromStart)
{
  Eigen::VectorXd position(2);
  position << 0.1, 0.2;
  command_language::StateWaypoint state_waypoint({ "joint_1", "joint_2" }, position);
  state_waypoint.setTime(2.25);
  command_language::StateWaypointPoly input(state_waypoint);

  instruction_msgs::StateWaypoint msg;
  ASSERT_TRUE(tesseract_planning_conversions::cpp_ros_conversion::toMsg(msg, input));
  EXPECT_EQ(msg.time_from_start.sec, 2);
  EXPECT_EQ(msg.time_from_start.nanosec, 250000000U);

  command_language::StateWaypointPoly output(
      command_language::StateWaypoint({ "joint_1", "joint_2" }, Eigen::VectorXd::Zero(2)));
  ASSERT_TRUE(tesseract_planning_conversions::cpp_ros_conversion::fromMsg(output, msg));
  EXPECT_DOUBLE_EQ(output.getTime(), 2.25);
}

TEST(InstructionConversions, RoundTripsSupportedWaypointAlternatives)
{
  instruction_msgs::WaypointPoly cartesian;
  cartesian.cartesian.push_back(makeCartesianWaypoint());
  const auto cartesian_output =
      tesseract_planning_conversions::toMsg(tesseract_planning_conversions::fromMsg(cartesian));
  ASSERT_EQ(cartesian_output.cartesian.size(), 1U);
  const auto& expected_cartesian = cartesian.cartesian.front();
  const auto& actual_cartesian = cartesian_output.cartesian.front();
  EXPECT_EQ(actual_cartesian.waypoint_name, expected_cartesian.waypoint_name);
  EXPECT_DOUBLE_EQ(actual_cartesian.transform.position.x, expected_cartesian.transform.position.x);
  EXPECT_DOUBLE_EQ(actual_cartesian.transform.position.y, expected_cartesian.transform.position.y);
  EXPECT_DOUBLE_EQ(actual_cartesian.transform.position.z, expected_cartesian.transform.position.z);
  EXPECT_NEAR(actual_cartesian.transform.orientation.x, expected_cartesian.transform.orientation.x, 1e-15);
  EXPECT_NEAR(actual_cartesian.transform.orientation.y, expected_cartesian.transform.orientation.y, 1e-15);
  EXPECT_NEAR(actual_cartesian.transform.orientation.z, expected_cartesian.transform.orientation.z, 1e-15);
  EXPECT_NEAR(actual_cartesian.transform.orientation.w, expected_cartesian.transform.orientation.w, 1e-15);
  EXPECT_EQ(actual_cartesian.lower_tolerances, expected_cartesian.lower_tolerances);
  EXPECT_EQ(actual_cartesian.upper_tolerances, expected_cartesian.upper_tolerances);

  instruction_msgs::WaypointPoly joint;
  joint.joint.push_back(makeJointWaypoint());
  EXPECT_EQ(joint, tesseract_planning_conversions::toMsg(tesseract_planning_conversions::fromMsg(joint)));

  instruction_msgs::WaypointPoly state;
  state.state.push_back(makeStateWaypoint());
  EXPECT_EQ(state, tesseract_planning_conversions::toMsg(tesseract_planning_conversions::fromMsg(state)));
}

TEST(InstructionConversions, MapsMoveTypesExplicitly)
{
  static_assert(instruction_msgs::MoveInstruction::LINEAR ==
                static_cast<std::uint8_t>(command_language::MoveInstructionType::LINEAR));
  static_assert(instruction_msgs::MoveInstruction::FREESPACE ==
                static_cast<std::uint8_t>(command_language::MoveInstructionType::FREESPACE));

  const instruction_msgs::MoveInstruction default_msg;
  EXPECT_EQ(default_msg.move_type, instruction_msgs::MoveInstruction::FREESPACE);

  const auto freespace =
      tesseract_planning_conversions::fromMsg(makeJointMove(instruction_msgs::MoveInstruction::FREESPACE));
  EXPECT_EQ(freespace.getMoveType(), command_language::MoveInstructionType::FREESPACE);
  EXPECT_EQ(tesseract_planning_conversions::toMsg(freespace).move_type, instruction_msgs::MoveInstruction::FREESPACE);

  auto linear_msg = makeJointMove(instruction_msgs::MoveInstruction::LINEAR);
  linear_msg.profile = "LINEAR_PROFILE";
  const auto linear = tesseract_planning_conversions::fromMsg(linear_msg);
  EXPECT_EQ(linear.getMoveType(), command_language::MoveInstructionType::LINEAR);
  EXPECT_EQ(tesseract_planning_conversions::toMsg(linear).move_type, instruction_msgs::MoveInstruction::LINEAR);
}

TEST(InstructionConversions, ResolvesCompositeDefaultsAndInheritance)
{
  instruction_msgs::CompositeInstruction defaults;
  defaults.instructions.push_back(makeJointMove(instruction_msgs::MoveInstruction::FREESPACE));
  const auto default_program = tesseract_planning_conversions::fromMsg(defaults);
  EXPECT_EQ(default_program.getProfile(), command_language::DEFAULT_PROFILE_KEY);
  EXPECT_EQ(default_program.front().as<command_language::MoveInstructionPoly>().getProfile(),
            command_language::DEFAULT_PROFILE_KEY);

  instruction_msgs::CompositeInstruction named;
  named.profile = "REQUEST_PROFILE";
  named.manipulator_info.manipulator = "manipulator";
  named.manipulator_info.working_frame = "world";
  named.manipulator_info.tcp_frame = "tool0";
  named.instructions.push_back(makeJointMove(instruction_msgs::MoveInstruction::FREESPACE));
  const auto named_program = tesseract_planning_conversions::fromMsg(named);
  ASSERT_EQ(named_program.size(), 1U);
  EXPECT_EQ(named_program.front().as<command_language::MoveInstructionPoly>().getProfile(), "REQUEST_PROFILE");

  const auto normalized_msg = tesseract_planning_conversions::toMsg(named_program);
  EXPECT_EQ(normalized_msg.profile, "REQUEST_PROFILE");
  EXPECT_EQ(normalized_msg.instructions.front().profile, "REQUEST_PROFILE");
  EXPECT_EQ(normalized_msg.manipulator_info, named.manipulator_info);
}

TEST(InstructionConversions, RejectsInvalidWaypointPolymorphism)
{
  instruction_msgs::WaypointPoly empty;
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(empty), std::invalid_argument);

  instruction_msgs::WaypointPoly multiple;
  multiple.cartesian.push_back(makeCartesianWaypoint());
  multiple.joint.push_back(makeJointWaypoint());
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(multiple), std::invalid_argument);
}

TEST(InstructionConversions, RejectsInvalidWaypointData)
{
  auto cartesian = makeCartesianWaypoint();
  cartesian.transform.orientation.x = 0.0;
  cartesian.transform.orientation.y = 0.0;
  cartesian.transform.orientation.z = 0.0;
  cartesian.transform.orientation.w = 0.0;
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(cartesian), std::invalid_argument);

  cartesian = makeCartesianWaypoint();
  cartesian.lower_tolerances[0] = 0.1;
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(cartesian), std::invalid_argument);

  auto joint = makeJointWaypoint();
  joint.position.pop_back();
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(joint), std::invalid_argument);

  joint = makeJointWaypoint();
  joint.joint_names[1] = joint.joint_names[0];
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(joint), std::invalid_argument);

  auto state = makeStateWaypoint();
  state.velocity.pop_back();
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(state), std::invalid_argument);

  state = makeStateWaypoint();
  state.time_from_start.sec = -1;
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(state), std::invalid_argument);

}

TEST(InstructionConversions, RejectsUnsupportedMoveAndEmptyProgram)
{
  auto move = makeJointMove(42);
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(move), std::invalid_argument);

  instruction_msgs::CompositeInstruction empty;
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(empty), std::invalid_argument);

  command_language::JointWaypoint waypoint({ "joint_1" }, { 0.0 });
  command_language::MoveInstruction circular(
      waypoint, command_language::MoveInstructionType::CIRCULAR, command_language::DEFAULT_PROFILE_KEY);
  EXPECT_THROW(tesseract_planning_conversions::toMsg(command_language::MoveInstructionPoly(circular)),
               std::invalid_argument);
}
