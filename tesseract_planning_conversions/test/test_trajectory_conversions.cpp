#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include <boost/lexical_cast.hpp>
#include <boost/uuid/uuid.hpp>
#include <boost/uuid/uuid_io.hpp>

#include <tesseract_planning_conversions/trajectory_conversions.hpp>

namespace {
trajectory_msgs::msg::JointTrajectory makeTrajectory() {
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.header.frame_id = "world";
  trajectory.joint_names = {"joint_1", "joint_2"};

  trajectory_msgs::msg::JointTrajectoryPoint first;
  first.positions = {0.0, 0.5};
  first.velocities = {0.1, 0.2};
  first.accelerations = {0.3, 0.4};
  first.effort = {0.5, 0.6};
  first.time_from_start.nanosec = 250000000;
  trajectory.points.push_back(first);

  trajectory_msgs::msg::JointTrajectoryPoint second;
  second.positions = {1.0, 1.5};
  second.time_from_start.sec = 2;
  trajectory.points.push_back(second);
  return trajectory;
}

std::vector<tesseract_msgs::msg::StringDoublePair> makeInitialState() {
  tesseract_msgs::msg::StringDoublePair first;
  first.first = "joint_1";
  first.second = -0.1;
  tesseract_msgs::msg::StringDoublePair second;
  second.first = "joint_2";
  second.second = -0.2;
  return {first, second};
}
} // namespace

TEST(TrajectoryConversions, BuildsCompleteWorkbenchMessage) {
  tesseract_msgs::msg::Trajectory output;
  std::string status;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(
      output, makeTrajectory(), makeInitialState(), "monitor", "planned motion",
      status));
  EXPECT_TRUE(status.empty());
  EXPECT_EQ(output.header.frame_id, "world");
  EXPECT_EQ(output.ns, "monitor");
  EXPECT_EQ(output.initial_state, makeInitialState());
  EXPECT_EQ(output.joint_trajectories_description, "planned motion");
  EXPECT_NO_THROW(
      boost::lexical_cast<boost::uuids::uuid>(output.joint_trajectories_uuid));
  ASSERT_EQ(output.joint_trajectories.size(), 1U);
  const auto &native = output.joint_trajectories.front();
  EXPECT_EQ(native.uuid, output.joint_trajectories_uuid);
  EXPECT_EQ(native.description, "planned motion");
  ASSERT_EQ(native.states.size(), 2U);
  EXPECT_EQ(native.states[0].joint_names, makeTrajectory().joint_names);
  EXPECT_EQ(native.states[0].position, makeTrajectory().points[0].positions);
  EXPECT_EQ(native.states[0].velocity, makeTrajectory().points[0].velocities);
  EXPECT_EQ(native.states[0].acceleration,
            makeTrajectory().points[0].accelerations);
  EXPECT_EQ(native.states[0].effort, makeTrajectory().points[0].effort);
  EXPECT_EQ(native.states[0].time_from_start,
            makeTrajectory().points[0].time_from_start);
}

TEST(TrajectoryConversions, GeneratesFreshUuidForEachResult) {
  tesseract_msgs::msg::Trajectory first;
  tesseract_msgs::msg::Trajectory second;
  std::string status;
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(
      first, makeTrajectory(), makeInitialState(), "monitor", "first", status));
  ASSERT_TRUE(tesseract_planning_conversions::toMsg(
      second, makeTrajectory(), makeInitialState(), "monitor", "second",
      status));
  EXPECT_NE(first.joint_trajectories_uuid, second.joint_trajectories_uuid);
}

TEST(TrajectoryConversions, RejectsInvalidTrajectoryAndInitialState) {
  tesseract_msgs::msg::Trajectory output;
  std::string status;

  auto invalid_trajectory = makeTrajectory();
  invalid_trajectory.points.front().positions.pop_back();
  EXPECT_FALSE(tesseract_planning_conversions::toMsg(
      output, invalid_trajectory, makeInitialState(), "monitor", "invalid",
      status));
  EXPECT_FALSE(status.empty());

  auto incomplete_state = makeInitialState();
  incomplete_state.pop_back();
  EXPECT_FALSE(tesseract_planning_conversions::toMsg(
      output, makeTrajectory(), incomplete_state, "monitor", "invalid",
      status));
  EXPECT_FALSE(status.empty());

  auto nonfinite_trajectory = makeTrajectory();
  nonfinite_trajectory.points.front().positions.front() = NAN;
  EXPECT_FALSE(tesseract_planning_conversions::toMsg(
      output, nonfinite_trajectory, makeInitialState(), "monitor", "invalid",
      status));
  EXPECT_FALSE(status.empty());
}
