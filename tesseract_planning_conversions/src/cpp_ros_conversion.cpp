//
// Created by fabian on 13.08.26.
// Update time consideratio StateWaypoint by yasmine 25.08.26.
//


#include "tesseract_planning_conversions/cpp_ros_conversion.h"
#include <tesseract_rosutils/utils.h>

#include <cmath>
#include <cstdint>

using namespace tesseract_planning_instruction_msgs::msg;


namespace tesseract_planning_conversions::cpp_ros_conversion
{


    template <std::size_t  N>
    bool fromMsg(Eigen::VectorXd& eigen, const std::array<double, N>& array) {
        eigen = Eigen::VectorXd::Map(array.data(), static_cast<long>(array.size()));
        return true;
    }
    template <std::size_t  N>
    bool toMsg(std::array<double, N>& array, const Eigen::VectorXd& vector) {
        std::copy_n(vector.data(), N, array.data());
        return true;
    }

    bool fromMsg(Eigen::VectorXd& eigen, const std::vector<double>& vector) {
        eigen = Eigen::VectorXd::Map(vector.data(), static_cast<long>(vector.size()));
        return true;
    }
    bool toMsg(std::vector<double>& vector, const Eigen::VectorXd& eigen) {
        vector.resize(eigen.size());
        std::copy_n(eigen.data(), eigen.size(), vector.data());
        return true;
    }

    bool fromMsg(double& time_from_start, const builtin_interfaces::msg::Duration& msg) {
        time_from_start = static_cast<double>(msg.sec) + static_cast<double>(msg.nanosec) * 1.0e-9;
        return true;
    }
    bool toMsg(builtin_interfaces::msg::Duration& msg, double time_from_start) {
        const double whole_seconds = std::floor(time_from_start);

        msg.sec = static_cast<std::int32_t>(whole_seconds);
        msg.nanosec = static_cast<std::uint32_t>(
            std::llround((time_from_start - whole_seconds) * 1.0e9));

        if (msg.nanosec == 1000000000U)
        {
            ++msg.sec;
            msg.nanosec = 0;
        }

        return true;
    }

    bool toMsg(CartesianWaypoint& msg, const tesseract::command_language::CartesianWaypointPoly& waypoint_poly)
    {
        msg.waypoint_name = waypoint_poly.getName();
        tesseract_rosutils::toMsg(msg.transform, waypoint_poly.getTransform());

        // TODO: account for optional tolerances
        // if (waypoint_poly.getLowerTolerance().size() != 0)
        //     toMsg(msg.lower_tolerances, waypoint_poly.getLowerTolerance());
        // if (waypoint_poly.getUpperTolerance().size() != 0)
        //     toMsg(msg.upper_tolerances, waypoint_poly.getUpperTolerance());

        return true;
    }
    bool fromMsg(tesseract::command_language::CartesianWaypointPoly& waypoint, const CartesianWaypoint& msg)
    {
        waypoint.setName(msg.waypoint_name);
        tesseract_rosutils::fromMsg(waypoint.getTransform(), msg.transform);

        // TODO: account for optional tolerances
        // fromMsg(waypoint.getLowerTolerance(), msg.lower_tolerances);
        // fromMsg(waypoint.getUpperTolerance(), msg.upper_tolerances);
        return true;
    }


    bool toMsg(JointWaypoint& msg, const tesseract::command_language::JointWaypointPoly& waypoint_poly)
    {
        msg.waypoint_name = waypoint_poly.getName();
        toMsg(msg.position, waypoint_poly.getPosition());
        msg.joint_names = waypoint_poly.getNames();

        // TODO: account for optional tolerances
        // if (waypoint_poly.getLowerTolerance().size() != 0)
        //     toMsg(msg.lower_tolerances, waypoint_poly.getLowerTolerance());
        // if (waypoint_poly.getUpperTolerance().size() != 0)
        //     toMsg(msg.upper_tolerances, waypoint_poly.getUpperTolerance());

        return true;
    }
    bool fromMsg(tesseract::command_language::JointWaypointPoly& waypoint, const JointWaypoint& msg)
    {
        waypoint.setName(msg.waypoint_name);
        fromMsg(waypoint.getPosition(), msg.position);
        waypoint.setNames(msg.joint_names);
        return true;
    }

    bool toMsg(StateWaypoint& msg, const tesseract::command_language::StateWaypointPoly& waypoint_poly)
    {
        msg.waypoint_name = waypoint_poly.getName();
        msg.joint_names = waypoint_poly.getNames();
        toMsg(msg.position, waypoint_poly.getPosition());
        toMsg(msg.velocity, waypoint_poly.getVelocity());
        toMsg(msg.acceleration, waypoint_poly.getAcceleration());
        toMsg(msg.effort, waypoint_poly.getEffort());
        toMsg(msg.time_from_start, waypoint_poly.getTime());

        return true;
    }
    bool fromMsg(tesseract::command_language::StateWaypointPoly& waypoint, const StateWaypoint& msg)
    {
        waypoint.setName(msg.waypoint_name);
        waypoint.setNames(msg.joint_names);
        fromMsg(waypoint.getPosition(), msg.position);
        fromMsg(waypoint.getVelocity(), msg.velocity);
        fromMsg(waypoint.getAcceleration(), msg.acceleration);
        fromMsg(waypoint.getEffort(), msg.effort);
        double time_from_start;
        fromMsg(time_from_start, msg.time_from_start);
        waypoint.setTime(time_from_start);
        return true;
    }


    bool toMsg(WaypointPoly& msg, const tesseract::command_language::WaypointPoly& waypoint_poly)
    {
        msg.cartesian.clear();
        msg.joint.clear();
        msg.state.clear();

        if (waypoint_poly.isCartesianWaypoint())
        {
            CartesianWaypoint waypoint;
            toMsg(waypoint, waypoint_poly.as<tesseract::command_language::CartesianWaypointPoly>());
            msg.cartesian.push_back(waypoint);
            return true;
        }
        if (waypoint_poly.isJointWaypoint())
        {
            JointWaypoint waypoint;
            toMsg(waypoint, waypoint_poly.as<tesseract::command_language::JointWaypointPoly>());
            msg.joint.push_back(waypoint);
            return true;
        }
        if (waypoint_poly.isStateWaypoint())
        {
            StateWaypoint waypoint;
            toMsg(waypoint, waypoint_poly.as<tesseract::command_language::StateWaypointPoly>());
            msg.state.push_back(waypoint);
            return true;
        }

        return false;

    }

    bool fromMsg(tesseract::command_language::WaypointPoly& waypoint, const WaypointPoly& msg)
    {
        if (!msg.cartesian.empty())
        {
            fromMsg(waypoint.as<tesseract::command_language::CartesianWaypointPoly>(), msg.cartesian[0]);
            return msg.joint.empty() && msg.state.empty();
        }
        if (!msg.joint.empty())
        {
            fromMsg(waypoint.as<tesseract::command_language::JointWaypointPoly>(), msg.joint[0]);
            return msg.cartesian.empty() && msg.state.empty();
        }
        if (!msg.state.empty())
        {
            fromMsg(waypoint.as<tesseract::command_language::StateWaypointPoly>(), msg.state[0]);
            return msg.cartesian.empty() && msg.joint.empty();
        }
        return false;
    }

    bool toMsg(ManipulatorInfo& msg, const tesseract::common::ManipulatorInfo& manipulator_info) {

        msg.manipulator = manipulator_info.manipulator;
        msg.working_frame = manipulator_info.working_frame;
        msg.tcp_frame = manipulator_info.tcp_frame;
        msg.manipulator_ik_solver = manipulator_info.manipulator_ik_solver;

        return true;
    }
    bool fromMsg(tesseract::common::ManipulatorInfo& manipulator_info, const ManipulatorInfo& msg) {

        manipulator_info.manipulator = msg.manipulator;
        manipulator_info.working_frame = msg.working_frame;
        manipulator_info.tcp_frame = msg.tcp_frame;
        manipulator_info.manipulator_ik_solver = msg.manipulator_ik_solver;

        return true;
    }

    bool toMsg(MoveInstruction& msg, const tesseract::command_language::MoveInstructionPoly& instruction_poly) {
        toMsg(msg.waypoint, instruction_poly.getWaypoint());
        toMsg(msg.manipulator_info, instruction_poly.getManipulatorInfo());
        msg.profile = instruction_poly.getProfile();
        return true;
    }
    bool fromMsg(tesseract::command_language::MoveInstructionPoly& instruction_poly, const MoveInstruction& msg) {
        fromMsg(instruction_poly.getWaypoint(), msg.waypoint);
        fromMsg(instruction_poly.getManipulatorInfo(), msg.manipulator_info);
        instruction_poly.setProfile(msg.profile);
        return true;
    }
}
