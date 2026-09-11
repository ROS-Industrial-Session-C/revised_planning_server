#ifndef TESSERACT_PLANNING_CONVERSIONS__TRAJECTORY_CONVERSIONS_HPP_
#define TESSERACT_PLANNING_CONVERSIONS__TRAJECTORY_CONVERSIONS_HPP_

/**
 * @file trajectory_conversions.hpp
 * @brief Builds native Tesseract Workbench trajectory messages from standard
 * ROS 2 joint trajectories.
 */

#include <string>
#include <vector>

#include <tesseract_msgs/msg/string_double_pair.hpp>
#include <tesseract_msgs/msg/trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <tesseract_planning_conversions/visibility_control.hpp>

namespace tesseract_planning_conversions {
/**
 * @brief Convert a standard ROS trajectory into a complete Workbench message.
 *
 * A fresh UUID is generated for every successful conversion. The supplied
 * initial state must contain every joint used by the trajectory.
 *
 * @param output Complete native Workbench trajectory message.
 * @param trajectory Standard ROS joint trajectory.
 * @param initial_state Environment joint state captured at planning start.
 * @param monitor_namespace Namespace of the associated Tesseract monitor.
 * @param description Human-readable trajectory description.
 * @param status_message Empty on success; validation or conversion error on
 * failure.
 * @return True when conversion succeeds.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
bool toMsg(
    tesseract_msgs::msg::Trajectory &output,
    const trajectory_msgs::msg::JointTrajectory &trajectory,
    const std::vector<tesseract_msgs::msg::StringDoublePair> &initial_state,
    const std::string &monitor_namespace, const std::string &description,
    std::string &status_message);
} // namespace tesseract_planning_conversions

#endif // TESSERACT_PLANNING_CONVERSIONS__TRAJECTORY_CONVERSIONS_HPP_
