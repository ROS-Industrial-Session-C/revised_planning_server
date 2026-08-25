//
// Created by fabian on 13.08.26.
//

#ifndef TESSERACT_TEST_WS_INSTRUCTION_POLY_CONVERSION_H
#define TESSERACT_TEST_WS_INSTRUCTION_POLY_CONVERSION_H

#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/poly/instruction_poly.h>


#include <tesseract/common/manipulator_info.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/move_instruction.h>

#include <tesseract_planning_instruction_msgs/msg/cartesian_waypoint.hpp>
#include <tesseract_planning_instruction_msgs/msg/joint_waypoint.hpp>
#include <tesseract_planning_instruction_msgs/msg/state_waypoint.hpp>
#include <tesseract_planning_instruction_msgs/msg/waypoint_poly.hpp>
#include <tesseract_planning_instruction_msgs/msg/manipulator_info.hpp>
#include <tesseract_planning_instruction_msgs/msg/move_instruction.hpp>
#include <builtin_interfaces/msg/duration.hpp>


namespace tesseract_planning_conversions::cpp_ros_conversion
{

    template <std::size_t  N>
    bool fromMsg(Eigen::VectorXd& eigen, const std::array<double, N>& array);
    template <std::size_t  N>
    bool toMsg(std::array<double, N>& array, const Eigen::VectorXd& vector);

    bool fromMsg(Eigen::VectorXd& eigen, const std::vector<double>& vector);
    bool toMsg(std::vector<double>& vector, const Eigen::VectorXd& eigen);

    bool fromMsg(double& time_from_start, const builtin_interfaces::msg::Duration& msg);
    bool toMsg(builtin_interfaces::msg::Duration& msg, double time_from_start);


    bool toMsg(tesseract_planning_instruction_msgs::msg::CartesianWaypoint& msg, const tesseract::command_language::CartesianWaypointPoly& waypoint_poly);
    bool fromMsg(tesseract::command_language::CartesianWaypointPoly& waypoint, const tesseract_planning_instruction_msgs::msg::CartesianWaypoint& msg);

    bool toMsg(tesseract_planning_instruction_msgs::msg::JointWaypoint& msg, const tesseract::command_language::JointWaypointPoly& waypoint_poly);
    bool fromMsg(tesseract::command_language::JointWaypointPoly& waypoint, const tesseract_planning_instruction_msgs::msg::JointWaypoint& msg);

    bool toMsg(tesseract_planning_instruction_msgs::msg::StateWaypoint& msg, const tesseract::command_language::StateWaypointPoly& waypoint_poly);
    bool fromMsg(tesseract::command_language::StateWaypointPoly& waypoint, const tesseract_planning_instruction_msgs::msg::StateWaypoint& msg);

    bool toMsg(tesseract_planning_instruction_msgs::msg::WaypointPoly& msg, const tesseract::command_language::WaypointPoly& waypoint_poly);
    bool fromMsg(tesseract::command_language::WaypointPoly& waypoint, const tesseract_planning_instruction_msgs::msg::WaypointPoly& msg);

    bool toMsg(tesseract_planning_instruction_msgs::msg::ManipulatorInfo& msg, const tesseract::common::ManipulatorInfo& manipulator_info);
    bool fromMsg(tesseract::common::ManipulatorInfo& manipulator_info, const tesseract_planning_instruction_msgs::msg::ManipulatorInfo& msg);

    bool toMsg(tesseract_planning_instruction_msgs::msg::MoveInstruction& msg, const tesseract::command_language::MoveInstructionPoly& instruction_poly);
    bool fromMsg(tesseract::command_language::MoveInstructionPoly& instruction_poly, const tesseract_planning_instruction_msgs::msg::MoveInstruction& msg);
}

#endif //TESSERACT_TEST_WS_INSTRUCTION_POLY_CONVERSION_H
