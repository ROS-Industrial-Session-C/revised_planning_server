#include <gtest/gtest.h>

#include <Eigen/Core>

#include <tesseract_planning_conversions/profile_conversions.hpp>

TEST(ProfileConversions, MoveProfileRoundTrip)
{
  tesseract::motion_planners::TrajOptDefaultMoveProfile input;

  input.cartesian_cost_config.enabled = true;
  input.cartesian_cost_config.use_tolerance_override = true;
  input.cartesian_cost_config.lower_tolerance =
      (Eigen::VectorXd(6) << -0.01, -0.02, -0.03, -0.1, -0.2, -0.3).finished();
  input.cartesian_cost_config.upper_tolerance =
      (Eigen::VectorXd(6) << 0.01, 0.02, 0.03, 0.1, 0.2, 0.3).finished();
  input.cartesian_cost_config.coeff =
      (Eigen::VectorXd(6) << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0).finished();

  input.cartesian_constraint_config.enabled = true;
  input.joint_cost_config.enabled = false;
  input.joint_constraint_config.enabled = true;
  input.joint_constraint_config.use_tolerance_override = true;
  input.joint_constraint_config.lower_tolerance = Eigen::VectorXd::Constant(6, -0.05);
  input.joint_constraint_config.upper_tolerance = Eigen::VectorXd::Constant(6, 0.05);
  input.joint_constraint_config.coeff = Eigen::VectorXd::LinSpaced(6, 1.0, 6.0);

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_EQ(input, *output);
  EXPECT_EQ(msg, tesseract_planning_conversions::toMsg(*output));
}

TEST(ProfileConversions, CompositeProfileExampleRoundTrip)
{
  tesseract::motion_planners::TrajOptDefaultCompositeProfile input;

  input.collision_cost_config = trajopt_common::TrajOptCollisionConfig(0.025, 1.0);
  input.collision_cost_config.enabled = true;
  input.collision_cost_config.collision_check_config.type =
      tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;

  input.collision_constraint_config = trajopt_common::TrajOptCollisionConfig(0.0, 1.0);
  input.collision_constraint_config.enabled = true;
  input.collision_constraint_config.collision_check_config.type =
      tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;

  input.smooth_velocities = true;
  input.smooth_accelerations = false;
  input.smooth_jerks = false;
  input.velocity_coeff = Eigen::VectorXd::Ones(6);

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_EQ(input, *output);
  EXPECT_EQ(msg, tesseract_planning_conversions::toMsg(*output));

  ASSERT_EQ(msg.collision_cost_config.contact_manager_config.default_margin.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.collision_cost_config.contact_manager_config.default_margin.front(), 0.025);
  ASSERT_EQ(msg.collision_constraint_config.contact_manager_config.default_margin.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.collision_constraint_config.contact_manager_config.default_margin.front(), 0.0);
}

TEST(ProfileConversions, CartesianScalarConfigurationExpandsSemantically)
{
  tesseract::motion_planners::TrajOptCartesianWaypointConfig input;
  input.lower_tolerance = Eigen::VectorXd::Constant(1, -0.1);
  input.upper_tolerance = Eigen::VectorXd::Constant(1, 0.1);
  input.coeff = Eigen::VectorXd::Constant(1, 3.0);

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_EQ(output.lower_tolerance.size(), 6);
  EXPECT_TRUE(output.lower_tolerance.isApprox(Eigen::VectorXd::Constant(6, -0.1)));
  EXPECT_TRUE(output.upper_tolerance.isApprox(Eigen::VectorXd::Constant(6, 0.1)));
  EXPECT_TRUE(output.coeff.isApprox(Eigen::VectorXd::Constant(6, 3.0)));
}
