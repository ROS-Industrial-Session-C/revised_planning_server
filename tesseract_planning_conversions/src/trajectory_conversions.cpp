#include <tesseract_planning_conversions/trajectory_conversions.hpp>

#include <tesseract_rosutils/utils.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <unordered_set>
#include <utility>

#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>

#include <tesseract/common/joint_state.h>

namespace tesseract_planning_conversions {
namespace {
bool validateOptionalVector(const std::vector<double> &values,
                            std::size_t expected_size) {
  return values.empty() || values.size() == expected_size;
}

bool containsOnlyFiniteValues(const std::vector<double> &values) {
  return std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value); });
}

bool fail(std::string &status_message, std::string message) {
  status_message = std::move(message);
  return false;
}
} // namespace

bool toMsg(
    tesseract_msgs::msg::Trajectory &output,
    const trajectory_msgs::msg::JointTrajectory &trajectory,
    const std::vector<tesseract_msgs::msg::StringDoublePair> &initial_state,
    const std::string &monitor_namespace, const std::string &description,
    std::string &status_message) {
  output = tesseract_msgs::msg::Trajectory();
  status_message.clear();

  if (trajectory.joint_names.empty())
    return fail(status_message, "trajectory joint_names must not be empty");
  if (trajectory.points.empty())
    return fail(status_message, "trajectory points must not be empty");
  if (monitor_namespace.empty())
    return fail(status_message, "monitor_namespace must not be empty");
  if (initial_state.empty())
    return fail(status_message, "initial_state must not be empty");

  std::unordered_set<std::string> trajectory_joint_names;
  trajectory_joint_names.reserve(trajectory.joint_names.size());
  for (const auto &name : trajectory.joint_names) {
    if (name.empty())
      return fail(status_message, "trajectory joint names must not be empty");
    if (!trajectory_joint_names.insert(name).second)
      return fail(status_message, "trajectory joint names must be unique");
  }

  std::int64_t previous_time_nanoseconds{-1};
  const std::size_t joint_count = trajectory.joint_names.size();
  for (const auto &point : trajectory.points) {
    if (point.positions.size() != joint_count)
      return fail(status_message,
                  "every trajectory point must contain one position per joint");
    if (!validateOptionalVector(point.velocities, joint_count) ||
        !validateOptionalVector(point.accelerations, joint_count) ||
        !validateOptionalVector(point.effort, joint_count))
      return fail(status_message, "optional trajectory point vectors must be "
                                  "empty or match joint_names");
    if (!containsOnlyFiniteValues(point.positions) ||
        !containsOnlyFiniteValues(point.velocities) ||
        !containsOnlyFiniteValues(point.accelerations) ||
        !containsOnlyFiniteValues(point.effort))
      return fail(status_message, "trajectory point values must be finite");
    if (point.time_from_start.sec < 0 ||
        point.time_from_start.nanosec >= 1000000000U)
      return fail(status_message,
                  "trajectory times must be valid and non-negative");

    const std::int64_t time_nanoseconds =
        static_cast<std::int64_t>(point.time_from_start.sec) * 1000000000LL +
        point.time_from_start.nanosec;
    if (time_nanoseconds < previous_time_nanoseconds)
      return fail(status_message, "trajectory times must be nondecreasing");
    previous_time_nanoseconds = time_nanoseconds;
  }

  std::unordered_set<std::string> initial_state_names;
  initial_state_names.reserve(initial_state.size());
  for (const auto &pair : initial_state) {
    if (pair.first.empty())
      return fail(status_message,
                  "initial_state joint names must not be empty");
    if (!std::isfinite(pair.second))
      return fail(status_message, "initial_state values must be finite");
    if (!initial_state_names.insert(pair.first).second)
      return fail(status_message, "initial_state joint names must be unique");
  }
  for (const auto &name : trajectory.joint_names) {
    if (initial_state_names.find(name) == initial_state_names.end())
      return fail(status_message,
                  "initial_state must contain every trajectory joint");
  }

  try {
    auto native_trajectory = tesseract_rosutils::fromMsg(trajectory);
    native_trajectory.uuid = boost::uuids::random_generator()();
    native_trajectory.description = description;

    tesseract_msgs::msg::JointTrajectory native_trajectory_msg;
    tesseract_rosutils::toMsg(native_trajectory_msg, native_trajectory);

    // tesseract_rosutils intentionally omits effort from the common trajectory
    // conversion, but preserving it here is lossless and costs nothing.
    for (std::size_t index = 0; index < trajectory.points.size(); ++index)
      native_trajectory_msg.states[index].effort =
          trajectory.points[index].effort;

    output.header = trajectory.header;
    output.ns = monitor_namespace;
    output.initial_state = initial_state;
    output.joint_trajectories_uuid =
        boost::uuids::to_string(native_trajectory.uuid);
    output.joint_trajectories_description = description;
    output.joint_trajectories.push_back(std::move(native_trajectory_msg));
  } catch (const std::exception &error) {
    output = tesseract_msgs::msg::Trajectory();
    return fail(status_message,
                std::string("trajectory conversion failed: ") + error.what());
  }

  return true;
}
} // namespace tesseract_planning_conversions
