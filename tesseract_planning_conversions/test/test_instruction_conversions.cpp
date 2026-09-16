#include <gtest/gtest.h>

#include <cstdint>

#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/types.h>

#include <tesseract_planning_conversions/instruction_conversions.hpp>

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

TEST(InstructionConversions, RoundTripsSupportedWaypointAlternatives)
{
  instruction_msgs::WaypointPoly cartesian;
  cartesian.cartesian.push_back(makeCartesianWaypoint());
  command_language::WaypointPoly cartesian_waypoint;
  ASSERT_TRUE(tesseract_planning_conversions::fromMsg(cartesian_waypoint, cartesian));
  instruction_msgs::WaypointPoly cartesian_output;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(cartesian_output, cartesian_waypoint));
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
  command_language::WaypointPoly joint_waypoint;
  ASSERT_TRUE(tesseract_planning_conversions::fromMsg(joint_waypoint, joint));
  instruction_msgs::WaypointPoly joint_output;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(joint_output, joint_waypoint));
  EXPECT_EQ(joint, joint_output);

  instruction_msgs::WaypointPoly state;
  state.state.push_back(makeStateWaypoint());
  command_language::WaypointPoly state_waypoint;
  ASSERT_TRUE(tesseract_planning_conversions::fromMsg(state_waypoint, state));
  instruction_msgs::WaypointPoly state_output;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(state_output, state_waypoint));
  EXPECT_EQ(state, state_output);
}

TEST(InstructionConversions, MapsMoveTypesExplicitly)
{
  static_assert(instruction_msgs::MoveInstruction::LINEAR ==
                static_cast<std::uint8_t>(command_language::MoveInstructionType::LINEAR));
  static_assert(instruction_msgs::MoveInstruction::FREESPACE ==
                static_cast<std::uint8_t>(command_language::MoveInstructionType::FREESPACE));

  const instruction_msgs::MoveInstruction default_msg;
  EXPECT_EQ(default_msg.move_type, instruction_msgs::MoveInstruction::FREESPACE);

  command_language::MoveInstructionPoly freespace;
  ASSERT_TRUE(tesseract_planning_conversions::fromMsg(
      freespace, makeJointMove(instruction_msgs::MoveInstruction::FREESPACE)));
  EXPECT_EQ(freespace.getMoveType(), command_language::MoveInstructionType::FREESPACE);
  instruction_msgs::MoveInstruction freespace_output;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(freespace_output, freespace));
  EXPECT_EQ(freespace_output.move_type, instruction_msgs::MoveInstruction::FREESPACE);

  auto linear_msg = makeJointMove(instruction_msgs::MoveInstruction::LINEAR);
  linear_msg.profile = "LINEAR_PROFILE";
  command_language::MoveInstructionPoly linear;
  ASSERT_TRUE(tesseract_planning_conversions::fromMsg(linear, linear_msg));
  EXPECT_EQ(linear.getMoveType(), command_language::MoveInstructionType::LINEAR);
  instruction_msgs::MoveInstruction linear_output;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(linear_output, linear));
  EXPECT_EQ(linear_output.move_type, instruction_msgs::MoveInstruction::LINEAR);
}

TEST(InstructionConversions, ResolvesCompositeDefaultsAndInheritance)
{
  instruction_msgs::CompositeInstruction defaults;
  defaults.instructions.push_back(makeJointMove(instruction_msgs::MoveInstruction::FREESPACE));
  command_language::CompositeInstruction default_program;
  ASSERT_TRUE(tesseract_planning_conversions::fromMsg(default_program, defaults));
  EXPECT_EQ(default_program.getProfile(), command_language::DEFAULT_PROFILE_KEY);
  EXPECT_EQ(default_program.front().as<command_language::MoveInstructionPoly>().getProfile(),
            command_language::DEFAULT_PROFILE_KEY);

  instruction_msgs::CompositeInstruction named;
  named.profile = "REQUEST_PROFILE";
  named.manipulator_info.manipulator = "manipulator";
  named.manipulator_info.working_frame = "world";
  named.manipulator_info.tcp_frame = "tool0";
  named.manipulator_info.manipulator_ik_solver = "URInvKin";
  named.instructions.push_back(makeJointMove(instruction_msgs::MoveInstruction::FREESPACE));
  command_language::CompositeInstruction named_program;
  ASSERT_TRUE(tesseract_planning_conversions::fromMsg(named_program, named));
  ASSERT_EQ(named_program.size(), 1U);
  EXPECT_EQ(named_program.front().as<command_language::MoveInstructionPoly>().getProfile(), "REQUEST_PROFILE");

  instruction_msgs::CompositeInstruction normalized_msg;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(normalized_msg, named_program));
  EXPECT_EQ(normalized_msg.profile, "REQUEST_PROFILE");
  EXPECT_EQ(normalized_msg.instructions.front().profile, "REQUEST_PROFILE");
  EXPECT_EQ(normalized_msg.manipulator_info, named.manipulator_info);
  EXPECT_EQ(named_program.getManipulatorInfo().manipulator_ik_solver, "URInvKin");
}

TEST(InstructionConversions, RejectsInvalidWaypointPolymorphism)
{
  command_language::WaypointPoly output;
  instruction_msgs::WaypointPoly empty;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(output, empty));

  instruction_msgs::WaypointPoly multiple;
  multiple.cartesian.push_back(makeCartesianWaypoint());
  multiple.joint.push_back(makeJointWaypoint());
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(output, multiple));
}

TEST(InstructionConversions, RejectsInvalidWaypointData)
{
  auto cartesian = makeCartesianWaypoint();
  cartesian.transform.orientation.x = 0.0;
  cartesian.transform.orientation.y = 0.0;
  cartesian.transform.orientation.z = 0.0;
  cartesian.transform.orientation.w = 0.0;
  command_language::CartesianWaypoint cartesian_output;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(cartesian_output, cartesian));

  cartesian = makeCartesianWaypoint();
  cartesian.lower_tolerances[0] = 0.1;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(cartesian_output, cartesian));

  auto joint = makeJointWaypoint();
  joint.position.pop_back();
  command_language::JointWaypoint joint_output;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(joint_output, joint));

  joint = makeJointWaypoint();
  joint.joint_names[1] = joint.joint_names[0];
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(joint_output, joint));

  auto state = makeStateWaypoint();
  state.velocity.pop_back();
  command_language::StateWaypoint state_output;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(state_output, state));

  state = makeStateWaypoint();
  state.time_from_start.sec = -1;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(state_output, state));

}

TEST(InstructionConversions, RejectsUnsupportedMoveAndEmptyProgram)
{
  auto move = makeJointMove(42);
  command_language::MoveInstructionPoly move_output;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(move_output, move));

  instruction_msgs::CompositeInstruction empty;
  command_language::CompositeInstruction composite_output;
  EXPECT_FALSE(tesseract_planning_conversions::fromMsg(composite_output, empty));

  command_language::JointWaypoint waypoint({ "joint_1" }, { 0.0 });
  command_language::MoveInstruction circular(
      waypoint, command_language::MoveInstructionType::CIRCULAR, command_language::DEFAULT_PROFILE_KEY);
  instruction_msgs::MoveInstruction circular_output;
  EXPECT_FALSE(tesseract_planning_conversions::toMsg(
      circular_output, command_language::MoveInstructionPoly(circular)));
}
