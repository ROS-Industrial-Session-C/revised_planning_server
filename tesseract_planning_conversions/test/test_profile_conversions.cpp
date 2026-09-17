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

TEST(ProfileConversions, RRTConnectConfiguratorRoundTrip)
{
  tesseract::motion_planners::RRTConnectConfigurator input;
  input.range = 0.75;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
}

TEST(ProfileConversions, OMPLSolverConfigRoundTripSingleRRTConnect)
{
  tesseract::motion_planners::OMPLSolverConfig input;
  input.planning_time = 2.5;
  input.max_solutions = 3;
  input.simplify = true;
  input.optimize = false;

  auto rrt_connect = std::make_shared<tesseract::motion_planners::RRTConnectConfigurator>();
  rrt_connect->range = 0.4;
  input.planners = { rrt_connect };

  const auto msg = tesseract_planning_conversions::toMsg(input);
  EXPECT_DOUBLE_EQ(msg.planning_time, 2.5);
  EXPECT_EQ(msg.max_solutions, 3);
  EXPECT_TRUE(msg.simplify);
  EXPECT_FALSE(msg.optimize);
  ASSERT_EQ(msg.planners.size(), 1U);
  ASSERT_EQ(msg.planners.front().rrt_connect.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.planners.front().rrt_connect.front().range, 0.4);

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  EXPECT_EQ(output, input);
}

TEST(ProfileConversions, OMPLSolverConfigRejectsUnsupportedPlanner)
{
  tesseract::motion_planners::OMPLSolverConfig input;
  input.planners = { std::make_shared<tesseract::motion_planners::SBLConfigurator>() };

  EXPECT_THROW(tesseract_planning_conversions::toMsg(input), std::invalid_argument);
}

TEST(ProfileConversions, OMPLSolverConfigFromMsgRejectsNonPositivePlanningTime)
{
  tesseract_planning_profile_msgs::msg::OMPLSolverConfig msg;
  msg.planning_time = 0.0;
  msg.max_solutions = 1;

  EXPECT_THROW(tesseract_planning_conversions::fromMsg(msg), std::invalid_argument);
}

TEST(ProfileConversions, OMPLRealVectorMoveProfileRoundTrip)
{
  tesseract::motion_planners::OMPLRealVectorMoveProfile input;
  input.solver_config.optimize = false;
  input.solver_config.max_solutions = 5;
  input.solver_config.planning_time = 1.5;

  auto rrt_connect = std::make_shared<tesseract::motion_planners::RRTConnectConfigurator>();
  rrt_connect->range = 0.1;
  input.solver_config.planners = { rrt_connect };

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_EQ(*output, input);

  const auto poly_msg = tesseract_planning_conversions::toMsg(static_cast<const tesseract::common::Profile&>(input));
  ASSERT_EQ(poly_msg.ompl_real_vector_move.size(), 1U);

  const auto base_output = tesseract_planning_conversions::fromMsg(poly_msg);
  const auto cast_output =
      std::dynamic_pointer_cast<const tesseract::motion_planners::OMPLRealVectorMoveProfile>(base_output);
  ASSERT_NE(cast_output, nullptr);
  EXPECT_EQ(*cast_output, input);
}
