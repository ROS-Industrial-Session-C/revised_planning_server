#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cmath>
#include <limits>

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

  ASSERT_EQ(msg.collision_cost_config.size(), 1U);
  ASSERT_EQ(msg.collision_cost_config.front().contact_manager_config.size(), 1U);
  ASSERT_EQ(msg.collision_cost_config.front().contact_manager_config.front().default_margin.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.collision_cost_config.front().contact_manager_config.front().default_margin.front(), 0.025);
  ASSERT_EQ(msg.collision_constraint_config.size(), 1U);
  ASSERT_EQ(msg.collision_constraint_config.front().contact_manager_config.size(), 1U);
  ASSERT_EQ(msg.collision_constraint_config.front().contact_manager_config.front().default_margin.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.collision_constraint_config.front().contact_manager_config.front().default_margin.front(), 0.0);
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

TEST(ProfileConversions, BiTRRTConfiguratorRoundTrip)
{
  tesseract::motion_planners::BiTRRTConfigurator input;
  input.range = 0.75;
  input.temp_change_factor = 0.2;
  input.cost_threshold = 12.5;
  input.init_temperature = 50.0;
  input.frontier_threshold = 0.3;
  input.frontier_node_ratio = 0.2;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->temp_change_factor, input.temp_change_factor);
  EXPECT_DOUBLE_EQ(output->cost_threshold, input.cost_threshold);
  EXPECT_DOUBLE_EQ(output->init_temperature, input.init_temperature);
  EXPECT_DOUBLE_EQ(output->frontier_threshold, input.frontier_threshold);
  EXPECT_DOUBLE_EQ(output->frontier_node_ratio, input.frontier_node_ratio);
}

TEST(ProfileConversions, BKPIECE1ConfiguratorRoundTrip)
{
  tesseract::motion_planners::BKPIECE1Configurator input;
  input.range = 0.5;
  input.border_fraction = 0.8;
  input.failed_expansion_score_factor = 0.4;
  input.min_valid_path_fraction = 0.6;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->border_fraction, input.border_fraction);
  EXPECT_DOUBLE_EQ(output->failed_expansion_score_factor, input.failed_expansion_score_factor);
  EXPECT_DOUBLE_EQ(output->min_valid_path_fraction, input.min_valid_path_fraction);
}

TEST(ProfileConversions, ESTConfiguratorRoundTrip)
{
  tesseract::motion_planners::ESTConfigurator input;
  input.range = 0.5;
  input.goal_bias = 0.1;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->goal_bias, input.goal_bias);
}

TEST(ProfileConversions, KPIECE1ConfiguratorRoundTrip)
{
  tesseract::motion_planners::KPIECE1Configurator input;
  input.range = 0.5;
  input.goal_bias = 0.1;
  input.border_fraction = 0.8;
  input.failed_expansion_score_factor = 0.4;
  input.min_valid_path_fraction = 0.6;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->goal_bias, input.goal_bias);
  EXPECT_DOUBLE_EQ(output->border_fraction, input.border_fraction);
  EXPECT_DOUBLE_EQ(output->failed_expansion_score_factor, input.failed_expansion_score_factor);
  EXPECT_DOUBLE_EQ(output->min_valid_path_fraction, input.min_valid_path_fraction);
}

TEST(ProfileConversions, LazyPRMstarConfiguratorRoundTrip)
{
  tesseract::motion_planners::LazyPRMstarConfigurator input;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
}

TEST(ProfileConversions, LBKPIECE1ConfiguratorRoundTrip)
{
  tesseract::motion_planners::LBKPIECE1Configurator input;
  input.range = 0.5;
  input.border_fraction = 0.8;
  input.min_valid_path_fraction = 0.6;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->border_fraction, input.border_fraction);
  EXPECT_DOUBLE_EQ(output->min_valid_path_fraction, input.min_valid_path_fraction);
}

TEST(ProfileConversions, PRMConfiguratorRoundTrip)
{
  tesseract::motion_planners::PRMConfigurator input;
  input.max_nearest_neighbors = 15;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->max_nearest_neighbors, input.max_nearest_neighbors);
}

TEST(ProfileConversions, PRMstarConfiguratorRoundTrip)
{
  tesseract::motion_planners::PRMstarConfigurator input;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
}

TEST(ProfileConversions, RRTConfiguratorRoundTrip)
{
  tesseract::motion_planners::RRTConfigurator input;
  input.range = 0.5;
  input.goal_bias = 0.1;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->goal_bias, input.goal_bias);
}

TEST(ProfileConversions, RRTstarConfiguratorRoundTrip)
{
  tesseract::motion_planners::RRTstarConfigurator input;
  input.range = 0.5;
  input.goal_bias = 0.1;
  input.delay_collision_checking = false;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->goal_bias, input.goal_bias);
  EXPECT_EQ(output->delay_collision_checking, input.delay_collision_checking);
}

TEST(ProfileConversions, SBLConfiguratorRoundTrip)
{
  tesseract::motion_planners::SBLConfigurator input;
  input.range = 0.5;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
}

TEST(ProfileConversions, SPARSConfiguratorRoundTrip)
{
  tesseract::motion_planners::SPARSConfigurator input;
  input.max_failures = 500;
  input.dense_delta_fraction = 0.002;
  input.sparse_delta_fraction = 0.3;
  input.stretch_factor = 2.5;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->max_failures, input.max_failures);
  EXPECT_DOUBLE_EQ(output->dense_delta_fraction, input.dense_delta_fraction);
  EXPECT_DOUBLE_EQ(output->sparse_delta_fraction, input.sparse_delta_fraction);
  EXPECT_DOUBLE_EQ(output->stretch_factor, input.stretch_factor);
}

TEST(ProfileConversions, TRRTConfiguratorRoundTrip)
{
  tesseract::motion_planners::TRRTConfigurator input;
  input.range = 0.5;
  input.goal_bias = 0.1;
  input.temp_change_factor = 1.5;
  input.init_temperature = 0.01;
  input.frontier_threshold = 0.2;
  input.frontier_node_ratio = 0.3;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  ASSERT_NE(output, nullptr);
  EXPECT_DOUBLE_EQ(output->range, input.range);
  EXPECT_DOUBLE_EQ(output->goal_bias, input.goal_bias);
  EXPECT_DOUBLE_EQ(output->temp_change_factor, input.temp_change_factor);
  EXPECT_DOUBLE_EQ(output->init_temperature, input.init_temperature);
  EXPECT_DOUBLE_EQ(output->frontier_threshold, input.frontier_threshold);
  EXPECT_DOUBLE_EQ(output->frontier_node_ratio, input.frontier_node_ratio);
}

TEST(ProfileConversions, OMPLPlannerConfiguratorPolyRoundTripEachAlternative)
{
  const std::vector<tesseract::motion_planners::OMPLPlannerConfigurator::ConstPtr> inputs = {
    std::make_shared<tesseract::motion_planners::SBLConfigurator>(),
    std::make_shared<tesseract::motion_planners::ESTConfigurator>(),
    std::make_shared<tesseract::motion_planners::LBKPIECE1Configurator>(),
    std::make_shared<tesseract::motion_planners::BKPIECE1Configurator>(),
    std::make_shared<tesseract::motion_planners::KPIECE1Configurator>(),
    std::make_shared<tesseract::motion_planners::BiTRRTConfigurator>(),
    std::make_shared<tesseract::motion_planners::RRTConfigurator>(),
    std::make_shared<tesseract::motion_planners::RRTConnectConfigurator>(),
    std::make_shared<tesseract::motion_planners::RRTstarConfigurator>(),
    std::make_shared<tesseract::motion_planners::TRRTConfigurator>(),
    std::make_shared<tesseract::motion_planners::PRMConfigurator>(),
    std::make_shared<tesseract::motion_planners::PRMstarConfigurator>(),
    std::make_shared<tesseract::motion_planners::LazyPRMstarConfigurator>(),
    std::make_shared<tesseract::motion_planners::SPARSConfigurator>(),
  };

  for (const auto& input : inputs)
  {
    const auto msg = tesseract_planning_conversions::toMsg(*input);
    const auto output = tesseract_planning_conversions::fromMsg(msg);
    ASSERT_NE(output, nullptr);
    EXPECT_EQ(output->getType(), input->getType());
  }
}

TEST(ProfileConversions, OMPLPlannerConfiguratorPolyFromMsgRejectsEmptyOrMultipleAlternatives)
{
  tesseract_planning_profile_msgs::msg::OMPLPlannerConfiguratorPoly empty_msg;
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(empty_msg), std::invalid_argument);

  tesseract_planning_profile_msgs::msg::OMPLPlannerConfiguratorPoly multiple_msg;
  multiple_msg.rrt_connect.emplace_back();
  multiple_msg.rrt.emplace_back();
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(multiple_msg), std::invalid_argument);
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
  ASSERT_EQ(msg.planning_time.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.planning_time.front(), 2.5);
  ASSERT_EQ(msg.max_solutions.size(), 1U);
  EXPECT_EQ(msg.max_solutions.front(), 3);
  ASSERT_EQ(msg.simplify.size(), 1U);
  EXPECT_TRUE(msg.simplify.front());
  ASSERT_EQ(msg.optimize.size(), 1U);
  EXPECT_FALSE(msg.optimize.front());
  ASSERT_EQ(msg.planners.size(), 1U);
  ASSERT_EQ(msg.planners.front().rrt_connect.size(), 1U);
  ASSERT_EQ(msg.planners.front().rrt_connect.front().range.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.planners.front().rrt_connect.front().range.front(), 0.4);

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  EXPECT_EQ(output, input);
}

TEST(ProfileConversions, OMPLSolverConfigRoundTripMixedPlanners)
{
  tesseract::motion_planners::OMPLSolverConfig input;
  input.planning_time = 4.0;
  input.max_solutions = 2;

  auto rrt_star = std::make_shared<tesseract::motion_planners::RRTstarConfigurator>();
  rrt_star->range = 0.6;
  auto sbl = std::make_shared<tesseract::motion_planners::SBLConfigurator>();
  sbl->range = 0.3;
  input.planners = { rrt_star, sbl };

  const auto msg = tesseract_planning_conversions::toMsg(input);
  ASSERT_EQ(msg.planners.size(), 2U);
  ASSERT_EQ(msg.planners.at(0).rrt_star.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.planners.at(0).rrt_star.front().range.front(), 0.6);
  ASSERT_EQ(msg.planners.at(1).sbl.size(), 1U);
  EXPECT_DOUBLE_EQ(msg.planners.at(1).sbl.front().range.front(), 0.3);

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  EXPECT_EQ(output, input);
}

TEST(ProfileConversions, OMPLSolverConfigToMsgRejectsNullPlanner)
{
  tesseract::motion_planners::OMPLSolverConfig input;
  input.planners = { nullptr };

  EXPECT_THROW(tesseract_planning_conversions::toMsg(input), std::invalid_argument);
}

TEST(ProfileConversions, OMPLSolverConfigFromMsgRejectsNonPositivePlanningTime)
{
  tesseract_planning_profile_msgs::msg::OMPLSolverConfig msg;
  msg.planning_time = { 0.0 };
  msg.max_solutions = { 1 };

  EXPECT_THROW(tesseract_planning_conversions::fromMsg(msg), std::invalid_argument);
}

TEST(ProfileConversions, OMPLRealVectorMoveProfileFromMsgOverridesOnlyTheFieldsSent)
{
  // Only planning_time is sent: every other field must keep the Tesseract default, not the value of an
  // earlier request and not a message default.
  tesseract_planning_profile_msgs::msg::OMPLRealVectorMoveProfile msg;
  msg.solver_config = { tesseract_planning_profile_msgs::msg::OMPLSolverConfig() };
  msg.solver_config.front().planning_time = { 1.5 };

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  ASSERT_NE(output, nullptr);

  tesseract::motion_planners::OMPLRealVectorMoveProfile expected;
  expected.solver_config.planning_time = 1.5;
  EXPECT_EQ(*output, expected);
}

TEST(ProfileConversions, OMPLRealVectorMoveProfileFromMsgWithNothingSentIsTheTesseractDefault)
{
  const auto output =
      tesseract_planning_conversions::fromMsg(tesseract_planning_profile_msgs::msg::OMPLRealVectorMoveProfile());
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(*output, tesseract::motion_planners::OMPLRealVectorMoveProfile());
}

TEST(ProfileConversions, OMPLRealVectorMoveProfileFromMsgSentPlannersReplaceTheDefaultOnes)
{
  tesseract_planning_profile_msgs::msg::OMPLRealVectorMoveProfile msg;
  msg.solver_config = { tesseract_planning_profile_msgs::msg::OMPLSolverConfig() };
  tesseract_planning_profile_msgs::msg::OMPLPlannerConfiguratorPoly planner;
  planner.rrt_connect = { tesseract_planning_profile_msgs::msg::RRTConnectConfigurator() };
  msg.solver_config.front().planners = { planner };

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->solver_config.planners.size(), 1U);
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

TEST(ProfileConversions, MinLengthProfileRoundTrip)
{
  const tesseract::task_composer::MinLengthProfile input(25);

  const auto msg = tesseract_planning_conversions::toMsg(input);
  ASSERT_EQ(msg.min_length.size(), 1U);
  EXPECT_EQ(msg.min_length.front(), 25);

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(input, *output);

  const auto poly = tesseract_planning_conversions::toMsg(static_cast<const tesseract::common::Profile&>(input));
  ASSERT_EQ(poly.min_length.size(), 1U);
  const auto from_poly = tesseract_planning_conversions::fromMsg(poly);
  ASSERT_NE(from_poly, nullptr);
  EXPECT_EQ(input, dynamic_cast<const tesseract::task_composer::MinLengthProfile&>(*from_poly));
}

TEST(ProfileConversions, MinLengthProfileRejectsNonPositiveLength)
{
  tesseract_planning_profile_msgs::msg::MinLengthProfile msg;
  msg.min_length = { 0 };
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(msg), std::invalid_argument);
  msg.min_length = { -3 };
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(msg), std::invalid_argument);
}

// Fields a client leaves out keep the Tesseract default, whatever an earlier request sent.

TEST(ProfileConversions, CollisionCheckConfigFromMsgOverridesOnlyTheFieldsSent)
{
  tesseract_planning_profile_msgs::msg::CollisionCheckConfig msg;
  msg.longest_valid_segment_length = { 0.05 };

  tesseract::collision::CollisionCheckConfig target;
  target.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
  tesseract_planning_conversions::applyMsg(target, msg);

  EXPECT_DOUBLE_EQ(target.longest_valid_segment_length, 0.05);
  // Not in the message: left as the target had it.
  EXPECT_EQ(target.type, tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS);

  // fromMsg is applyMsg onto a default-constructed object.
  const auto fresh = tesseract_planning_conversions::fromMsg(msg);
  EXPECT_EQ(fresh.type, tesseract::collision::CollisionCheckConfig().type);
  EXPECT_DOUBLE_EQ(fresh.longest_valid_segment_length, 0.05);
}

TEST(ProfileConversions, OMPLConfiguratorFromMsgOverridesOnlyTheFieldsSent)
{
  tesseract_planning_profile_msgs::msg::RRTstarConfigurator msg;
  msg.goal_bias = { 0.2 };

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  ASSERT_NE(output, nullptr);
  const tesseract::motion_planners::RRTstarConfigurator defaults;
  EXPECT_DOUBLE_EQ(output->goal_bias, 0.2);
  EXPECT_DOUBLE_EQ(output->range, defaults.range);
  EXPECT_EQ(output->delay_collision_checking, defaults.delay_collision_checking);
}

TEST(ProfileConversions, BiTRRTCostThresholdLeftOutKeepsTheDefaultInfinity)
{
  const auto left_out = tesseract_planning_conversions::fromMsg(tesseract_planning_profile_msgs::msg::BiTRRTConfigurator());
  EXPECT_EQ(left_out->cost_threshold, tesseract::motion_planners::BiTRRTConfigurator().cost_threshold);

  tesseract_planning_profile_msgs::msg::BiTRRTConfigurator msg;
  msg.cost_threshold = { std::numeric_limits<double>::max() };  // the largest double stands for "no limit"
  EXPECT_TRUE(std::isinf(tesseract_planning_conversions::fromMsg(msg)->cost_threshold));
  msg.cost_threshold = { 3.5 };
  EXPECT_DOUBLE_EQ(tesseract_planning_conversions::fromMsg(msg)->cost_threshold, 3.5);
}

TEST(ProfileConversions, OMPLProfileCollisionConfigsFromMsgOverrideOnlyTheFieldsSent)
{
  tesseract_planning_profile_msgs::msg::OMPLRealVectorMoveProfile msg;
  msg.collision_check_config = { tesseract_planning_profile_msgs::msg::CollisionCheckConfig() };
  msg.collision_check_config.front().longest_valid_segment_length = { 0.02 };
  msg.contact_manager_config = { tesseract_planning_profile_msgs::msg::ContactManagerConfig() };
  msg.contact_manager_config.front().default_margin = { 0.01 };

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  ASSERT_NE(output, nullptr);
  tesseract::motion_planners::OMPLRealVectorMoveProfile expected;
  expected.collision_check_config.longest_valid_segment_length = 0.02;
  expected.contact_manager_config.default_margin = 0.01;
  EXPECT_EQ(*output, expected);
}

TEST(ProfileConversions, TrajOptCompositeFromMsgOverridesOnlyTheFieldsSent)
{
  tesseract_planning_profile_msgs::msg::TrajOptDefaultCompositeProfile msg;
  msg.smooth_jerks = { false };
  msg.collision_cost_config = { tesseract_planning_profile_msgs::msg::TrajOptCollisionConfig() };
  msg.collision_cost_config.front().max_num_cnt = { 7 };

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  ASSERT_NE(output, nullptr);
  tesseract::motion_planners::TrajOptDefaultCompositeProfile expected;
  expected.smooth_jerks = false;
  expected.collision_cost_config.max_num_cnt = 7;
  EXPECT_EQ(*output, expected);
}
