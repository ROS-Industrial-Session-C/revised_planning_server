#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <typeinfo>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <tesseract_planning_conversions/profile_conversions.hpp>

namespace conv = tesseract_planning_conversions;
namespace msgs = tesseract_planning_profile_msgs::msg;
namespace planners = tesseract::motion_planners;

// A message with every field left at its .msg default must produce exactly the profile Tesseract
// builds by default. This is what lets a client send only the fields it wants to change.
TEST(PipelineProfileDefaults, DefaultMessagesEqualTesseractDefaults)
{
  EXPECT_EQ(*conv::fromMsg(msgs::TrajOptOSQPSolverProfile()), planners::TrajOptOSQPSolverProfile());
  EXPECT_EQ(*conv::fromMsg(msgs::TrajOptIfoptDefaultMoveProfile()), planners::TrajOptIfoptDefaultMoveProfile());
  EXPECT_EQ(*conv::fromMsg(msgs::TrajOptIfoptDefaultCompositeProfile()),
            planners::TrajOptIfoptDefaultCompositeProfile());
  EXPECT_EQ(*conv::fromMsg(msgs::MinLengthProfile()), tesseract::task_composer::MinLengthProfile());
  EXPECT_EQ(*conv::fromMsg(msgs::ContactCheckProfile()), tesseract::task_composer::ContactCheckProfile());
  EXPECT_EQ(*conv::fromMsg(msgs::IterativeSplineParameterizationCompositeProfile()),
            tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile());
  EXPECT_EQ(*conv::fromMsg(msgs::IterativeSplineParameterizationMoveProfile()),
            tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile());
  EXPECT_EQ(*conv::descartesSolverProfileFromMsg<double>(msgs::DescartesLadderGraphSolverProfile()),
            planners::DescartesLadderGraphSolverProfile<double>());
  EXPECT_EQ(*conv::descartesMoveProfileFromMsg<double>(msgs::DescartesDefaultMoveProfile()),
            planners::DescartesDefaultMoveProfile<double>());
  EXPECT_EQ(*conv::descartesMoveProfileFromMsg<float>(msgs::DescartesDefaultMoveProfile()),
            planners::DescartesDefaultMoveProfile<float>());
  EXPECT_EQ(*conv::fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeMoveProfile>(
                msgs::SimplePlannerFixedSizeProfile()),
            planners::SimplePlannerFixedSizeMoveProfile());
  EXPECT_EQ(*conv::lvsProfileFromMsg<planners::SimplePlannerLVSMoveProfile>(msgs::SimplePlannerLVSProfile()),
            planners::SimplePlannerLVSMoveProfile());
  EXPECT_EQ(*conv::lvsProfileFromMsg<planners::SimplePlannerLVSNoIKMoveProfile>(msgs::SimplePlannerLVSProfile()),
            planners::SimplePlannerLVSNoIKMoveProfile());
}

TEST(PipelineProfileDefaults, DefaultProfilesRoundTripThroughMessages)
{
  const planners::TrajOptOSQPSolverProfile trajopt;
  EXPECT_EQ(conv::toMsg(trajopt), conv::toMsg(*conv::fromMsg(conv::toMsg(trajopt))));
  EXPECT_EQ(*conv::fromMsg(conv::toMsg(trajopt)), trajopt);

  const planners::TrajOptIfoptOSQPSolverProfile ifopt;
  EXPECT_EQ(conv::toMsg(ifopt), conv::toMsg(*conv::fromMsg(conv::toMsg(ifopt))));
  EXPECT_EQ(*conv::fromMsg(conv::toMsg(ifopt)), ifopt);
}

TEST(PipelineProfileConversions, TrajOptSolverProfileRoundTrip)
{
  msgs::TrajOptOSQPSolverProfile msg;
  msg.opt_params = { msgs::TrajOptSQPParameters() };
  msg.settings = { msgs::OSQPSolverSettings() };
  msg.opt_params.front().max_iter = { 120 };
  msg.opt_params.front().trust_box_size = { 0.05 };
  msg.opt_params.front().min_approx_improve_frac = { 1e-3 };
  msg.opt_params.front().max_time = { 4.5 };
  msg.opt_params.front().num_threads = { 4 };
  msg.settings.front().max_iter = { 2000 };
  msg.settings.front().eps_abs = { 1e-5 };
  msg.settings.front().polishing = { false };
  msg.settings.front().verbose = { true };
  msg.update_workspace = { true };

  const auto profile = conv::fromMsg(msg);
  ASSERT_NE(profile, nullptr);
  EXPECT_EQ(profile->opt_params.max_iter, 120);
  EXPECT_DOUBLE_EQ(profile->opt_params.min_approx_improve_frac, 1e-3);
  EXPECT_DOUBLE_EQ(profile->opt_params.max_time, 4.5);
  EXPECT_EQ(profile->settings.max_iter, 2000);
  EXPECT_EQ(profile->settings.polishing, 0);
  EXPECT_EQ(profile->settings.verbose, 1);
  EXPECT_TRUE(profile->update_workspace);
  EXPECT_EQ(*profile, *conv::fromMsg(conv::toMsg(*profile)));
}

TEST(PipelineProfileConversions, OsqpFieldsNotInTheMessageKeepTheirTesseractValue)
{
  const planners::TrajOptOSQPSolverProfile defaults;
  msgs::TrajOptOSQPSolverProfile msg;
  msg.settings = { msgs::OSQPSolverSettings() };
  msg.settings.front().rho = { 0.5 };
  const auto profile = conv::fromMsg(msg);
  EXPECT_EQ(profile->settings.device, defaults.settings.device);
  EXPECT_EQ(profile->settings.linsys_solver, defaults.settings.linsys_solver);
  EXPECT_EQ(profile->settings.allocate_solution, defaults.settings.allocate_solution);
  EXPECT_EQ(profile->settings.rho_is_vec, defaults.settings.rho_is_vec);
  EXPECT_EQ(profile->settings.cg_max_iter, defaults.settings.cg_max_iter);
}

TEST(PipelineProfileConversions, TrajOptIfoptSolverProfileRoundTrip)
{
  msgs::TrajOptIfoptOSQPSolverProfile msg;
  msg.opt_params = { msgs::TrajOptIfoptSQPParameters() };
  msg.settings = { msgs::OSQPSolverSettings() };
  msg.opt_params.front().max_iterations = { 75 };
  msg.opt_params.front().initial_trust_box_size = { 0.2 };
  msg.opt_params.front().max_time = { 10.0 };
  msg.settings.front().max_iter = { 5000 };
  msg.settings.front().check_termination = { 10 };

  const auto profile = conv::fromMsg(msg);
  ASSERT_NE(profile, nullptr);
  EXPECT_EQ(profile->opt_params.max_iterations, 75);
  EXPECT_DOUBLE_EQ(profile->opt_params.max_time, 10.0);
  EXPECT_EQ(profile->qp_settings->getSettings()->max_iter, 5000);
  const auto round_trip = conv::fromMsg(conv::toMsg(*profile));
  EXPECT_EQ(round_trip->opt_params.max_iterations, 75);
  EXPECT_EQ(round_trip->qp_settings->getSettings()->max_iter, 5000);
}

TEST(PipelineProfileConversions, TrajOptIfoptMoveAndCompositeRoundTrip)
{
  msgs::TrajOptIfoptDefaultMoveProfile move;
  msgs::TrajOptCartesianWaypointConfig cartesian_cost;
  cartesian_cost.enabled = { true };
  move.cartesian_cost_config = { cartesian_cost };
  msgs::TrajOptCartesianWaypointConfig constraint;
  constraint.use_tolerance_override = { true };
  constraint.lower_tolerance = { -0.01, -0.01, -0.01, -0.1, -0.1, -0.1 };
  constraint.upper_tolerance = { 0.01, 0.01, 0.01, 0.1, 0.1, 0.1 };
  move.cartesian_constraint_config = { constraint };
  msgs::TrajOptJointWaypointConfig joint_cost;
  joint_cost.enabled = { true };
  joint_cost.coeff = { 1.0, 2.0, 3.0, 4.0, 5.0, 6.0 };
  move.joint_cost_config = { joint_cost };
  const auto move_profile = conv::fromMsg(move);
  EXPECT_TRUE(move_profile->cartesian_cost_config.enabled);
  EXPECT_TRUE(move_profile->joint_cost_config.enabled);
  EXPECT_EQ(conv::toMsg(*move_profile).cartesian_cost_config.size(), 1U);
  EXPECT_EQ(*conv::fromMsg(conv::toMsg(*move_profile)), *move_profile);

  // Omitted configs keep Tesseract's default: cost terms disabled, constraint terms enabled.
  const auto omitted = conv::fromMsg(msgs::TrajOptIfoptDefaultMoveProfile());
  EXPECT_FALSE(omitted->cartesian_cost_config.enabled);
  EXPECT_FALSE(omitted->joint_cost_config.enabled);
  EXPECT_TRUE(omitted->cartesian_constraint_config.enabled);
  EXPECT_TRUE(omitted->joint_constraint_config.enabled);

  msgs::TrajOptIfoptDefaultCompositeProfile composite;
  composite.smooth_accelerations = { true };
  composite.velocity_coeff = { 1.0, 1.0, 1.0, 2.0, 2.0, 2.0 };
  composite.collision_cost_config = { msgs::TrajOptCollisionConfig() };
  composite.collision_cost_config.front().enabled = { true };
  composite.collision_cost_config.front().collision_check_config = { msgs::CollisionCheckConfig() };
  composite.collision_cost_config.front().collision_check_config.front().evaluator_type = {
    msgs::CollisionCheckConfig::EVALUATOR_LVS_DISCRETE
  };
  const auto composite_profile = conv::fromMsg(composite);
  EXPECT_TRUE(composite_profile->smooth_accelerations);
  EXPECT_EQ(composite_profile->collision_cost_config.collision_check_config.type,
            tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
  // Fields the message left out keep the Tesseract default.
  EXPECT_EQ(composite_profile->collision_constraint_config, planners::TrajOptIfoptDefaultCompositeProfile().collision_constraint_config);
  EXPECT_EQ(*composite_profile, *conv::fromMsg(conv::toMsg(*composite_profile)));
}

TEST(PipelineProfileConversions, SqpParametersRejectBadValues)
{
  msgs::TrajOptSQPParameters trajopt;
  trajopt.max_iter = { 0 };
  EXPECT_THROW(conv::fromMsg(trajopt), std::invalid_argument);
  trajopt = msgs::TrajOptSQPParameters();
  trajopt.trust_box_size = { -0.1 };
  EXPECT_THROW(conv::fromMsg(trajopt), std::invalid_argument);
  trajopt = msgs::TrajOptSQPParameters();
  trajopt.max_time = { 0.0 };
  EXPECT_THROW(conv::fromMsg(trajopt), std::invalid_argument);

  msgs::TrajOptIfoptSQPParameters ifopt;
  ifopt.max_iterations = { -1 };
  EXPECT_THROW(conv::fromMsg(ifopt), std::invalid_argument);
  ifopt = msgs::TrajOptIfoptSQPParameters();
  ifopt.initial_trust_box_size = { std::numeric_limits<double>::quiet_NaN() };
  EXPECT_THROW(conv::fromMsg(ifopt), std::invalid_argument);
}

TEST(PipelineProfileConversions, OsqpSettingsRejectBadValues)
{
  const auto reject = [](auto mutate) {
    msgs::TrajOptOSQPSolverProfile msg;
    msg.settings = { msgs::OSQPSolverSettings() };
    mutate(msg.settings.front());
    EXPECT_THROW(conv::fromMsg(msg), std::invalid_argument);
  };
  reject([](msgs::OSQPSolverSettings& s) { s.rho = { 0.0 }; });
  reject([](msgs::OSQPSolverSettings& s) { s.alpha = { 2.0 }; });
  reject([](msgs::OSQPSolverSettings& s) { s.adaptive_rho = { 4 }; });
  reject([](msgs::OSQPSolverSettings& s) { s.max_iter = { 0 }; });
  reject([](msgs::OSQPSolverSettings& s) {
    s.eps_abs = { 0.0 };
    s.eps_rel = { 0.0 };
  });
  reject([](msgs::OSQPSolverSettings& s) { s.eps_prim_inf = { -1.0 }; });
  reject([](msgs::OSQPSolverSettings& s) { s.time_limit = { -1.0 }; });
}

TEST(PipelineProfileConversions, SimplePlannerProfiles)
{
  msgs::SimplePlannerFixedSizeProfile fixed;
  fixed.freespace_steps = { 20 };
  fixed.linear_steps = { 5 };
  const auto assign = conv::fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeAssignMoveProfile>(fixed);
  EXPECT_EQ(assign->freespace_steps, 20);
  EXPECT_EQ(assign->linear_steps, 5);
  EXPECT_EQ(*assign, *conv::fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeAssignMoveProfile>(conv::toMsg(*assign)));

  fixed.linear_steps = { 0 };
  EXPECT_THROW(conv::fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeMoveProfile>(fixed),
               std::invalid_argument);

  msgs::SimplePlannerLVSProfile lvs;
  lvs.state_longest_valid_segment_length = { 0.2 };
  lvs.min_steps = { 4 };
  lvs.max_steps = { 50 };
  const auto no_ik = conv::lvsProfileFromMsg<planners::SimplePlannerLVSAssignNoIKMoveProfile>(lvs);
  EXPECT_DOUBLE_EQ(no_ik->state_longest_valid_segment_length, 0.2);
  EXPECT_EQ(no_ik->min_steps, 4);
  EXPECT_EQ(*no_ik, *conv::lvsProfileFromMsg<planners::SimplePlannerLVSAssignNoIKMoveProfile>(conv::toMsg(*no_ik)));

  lvs.max_steps = { 3 };  // below min_steps
  EXPECT_THROW(conv::lvsProfileFromMsg<planners::SimplePlannerLVSMoveProfile>(lvs), std::invalid_argument);
  lvs = msgs::SimplePlannerLVSProfile();
  lvs.translation_longest_valid_segment_length = { 0.0 };
  EXPECT_THROW(conv::lvsProfileFromMsg<planners::SimplePlannerLVSMoveProfile>(lvs), std::invalid_argument);
}

TEST(PipelineProfileConversions, DescartesProfiles)
{
  msgs::DescartesDefaultMoveProfile msg;
  msg.target_pose_fixed = { false };
  msg.target_pose_sample_axis = { 0.0, 1.0, 0.0 };
  msg.target_pose_sample_resolution = { 0.5 };
  msg.manipulator_ik_solver = "URInvKin";
  msg.enable_edge_collision = { true };
  msg.vertex_contact_manager_config = { msgs::ContactManagerConfig() };
  msg.vertex_contact_manager_config.front().default_margin = { 0.02 };
  msg.edge_collision_check_config = { msgs::CollisionCheckConfig() };
  msg.edge_collision_check_config.front().evaluator_type = { msgs::CollisionCheckConfig::EVALUATOR_LVS_DISCRETE };

  const auto as_double = conv::descartesMoveProfileFromMsg<double>(msg);
  const auto as_float = conv::descartesMoveProfileFromMsg<float>(msg);
  EXPECT_FALSE(as_double->target_pose_fixed);
  EXPECT_EQ(as_double->manipulator_ik_solver, "URInvKin");
  ASSERT_TRUE(as_double->vertex_contact_manager_config.default_margin.has_value());
  EXPECT_DOUBLE_EQ(*as_double->vertex_contact_manager_config.default_margin, 0.02);
  // The edge contact manager config was not sent: Tesseract's default (margin 0) is kept.
  ASSERT_TRUE(as_double->edge_contact_manager_config.default_margin.has_value());
  EXPECT_DOUBLE_EQ(*as_double->edge_contact_manager_config.default_margin, 0.0);
  EXPECT_EQ(conv::toMsg(*as_double), conv::toMsg(*as_float));

  msgs::DescartesDefaultMoveProfile bad;
  bad.target_pose_sample_axis = { 0.0, 0.0, 0.0 };
  EXPECT_THROW(conv::descartesMoveProfileFromMsg<double>(bad), std::invalid_argument);
  bad = msgs::DescartesDefaultMoveProfile();
  bad.target_pose_sample_min = { 1.0 };
  bad.target_pose_sample_max = { 0.0 };
  EXPECT_THROW(conv::descartesMoveProfileFromMsg<double>(bad), std::invalid_argument);

  msgs::DescartesLadderGraphSolverProfile solver;
  solver.num_threads = { 8 };
  EXPECT_EQ(conv::descartesSolverProfileFromMsg<float>(solver)->num_threads, 8);
  solver.num_threads = { 0 };
  EXPECT_THROW(conv::descartesSolverProfileFromMsg<double>(solver), std::invalid_argument);
}

TEST(PipelineProfileConversions, ContactCheckKeepsTesseractDefaultsForOmittedConfigs)
{
  const tesseract::task_composer::ContactCheckProfile defaults;
  const auto profile = conv::fromMsg(msgs::ContactCheckProfile());
  EXPECT_EQ(profile->collision_check_config.type, tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
  EXPECT_DOUBLE_EQ(profile->collision_check_config.longest_valid_segment_length, 0.05);
  ASSERT_TRUE(profile->contact_manager_config.default_margin.has_value());
  EXPECT_DOUBLE_EQ(*profile->contact_manager_config.default_margin, 0.0);
  EXPECT_EQ(*profile, defaults);

  msgs::ContactCheckProfile msg;
  msg.contact_manager_config = { msgs::ContactManagerConfig() };
  msg.contact_manager_config.front().default_margin = { 0.01 };
  const auto custom = conv::fromMsg(msg);
  EXPECT_DOUBLE_EQ(*custom->contact_manager_config.default_margin, 0.01);
  // The collision check config was omitted, so it is still Tesseract's default.
  EXPECT_DOUBLE_EQ(custom->collision_check_config.longest_valid_segment_length, 0.05);
  EXPECT_EQ(conv::toMsg(*custom).contact_manager_config.size(), 1U);
}

TEST(PipelineProfileConversions, IterativeSplineProfiles)
{
  msgs::IterativeSplineParameterizationCompositeProfile composite;
  composite.max_velocity_scaling_factor = { 0.2 };
  composite.max_acceleration_scaling_factor = { 0.3 };
  composite.override_limits = { true };
  composite.velocity_limits_lower = { -1.0, -2.0 };
  composite.velocity_limits_upper = { 1.0, 2.0 };
  composite.acceleration_limits_lower = { -3.0, -3.0 };
  composite.acceleration_limits_upper = { 3.0, 3.0 };
  composite.minimum_time_delta = { 1e-3 };

  const auto profile = conv::fromMsg(composite);
  ASSERT_EQ(profile->velocity_limits.rows(), 2);
  EXPECT_DOUBLE_EQ(profile->velocity_limits(1, 0), -2.0);
  EXPECT_DOUBLE_EQ(profile->velocity_limits(1, 1), 2.0);
  EXPECT_DOUBLE_EQ(profile->max_velocity_scaling_factor, 0.2);
  EXPECT_EQ(*profile, *conv::fromMsg(conv::toMsg(*profile)));

  auto bad = composite;
  bad.max_velocity_scaling_factor = { 1.5 };
  EXPECT_THROW(conv::fromMsg(bad), std::invalid_argument);
  bad = composite;
  bad.max_acceleration_scaling_factor = { 0.0 };
  EXPECT_THROW(conv::fromMsg(bad), std::invalid_argument);
  bad = composite;
  bad.velocity_limits_upper = { 1.0 };
  EXPECT_THROW(conv::fromMsg(bad), std::invalid_argument);
  bad = composite;
  bad.velocity_limits_lower = { 5.0, -2.0 };  // above its upper limit
  EXPECT_THROW(conv::fromMsg(bad), std::invalid_argument);

  msgs::IterativeSplineParameterizationMoveProfile move;
  move.max_velocity_scaling_factor = { 0.5 };
  const auto move_profile = conv::fromMsg(move);
  EXPECT_DOUBLE_EQ(move_profile->max_velocity_scaling_factor, 0.5);
  EXPECT_DOUBLE_EQ(move_profile->max_acceleration_scaling_factor, 1.0);
  EXPECT_EQ(*move_profile, *conv::fromMsg(conv::toMsg(*move_profile)));
  move.max_acceleration_scaling_factor = { 2.0 };
  EXPECT_THROW(conv::fromMsg(move), std::invalid_argument);
}

namespace
{
/// Every supported concrete profile, one instance each.
std::vector<tesseract::common::Profile::ConstPtr> allProfiles()
{
  return {
    std::make_shared<planners::TrajOptDefaultMoveProfile>(),
    std::make_shared<planners::TrajOptDefaultCompositeProfile>(),
    std::make_shared<planners::TrajOptOSQPSolverProfile>(),
    std::make_shared<planners::TrajOptIfoptDefaultMoveProfile>(),
    std::make_shared<planners::TrajOptIfoptDefaultCompositeProfile>(),
    std::make_shared<planners::TrajOptIfoptOSQPSolverProfile>(),
    std::make_shared<planners::OMPLRealVectorMoveProfile>(),
    std::make_shared<planners::DescartesDefaultMoveProfile<float>>(),
    std::make_shared<planners::DescartesDefaultMoveProfile<double>>(),
    std::make_shared<planners::DescartesLadderGraphSolverProfile<float>>(),
    std::make_shared<planners::DescartesLadderGraphSolverProfile<double>>(),
    std::make_shared<planners::SimplePlannerFixedSizeMoveProfile>(),
    std::make_shared<planners::SimplePlannerFixedSizeAssignMoveProfile>(),
    std::make_shared<planners::SimplePlannerFixedSizeAssignNoIKMoveProfile>(),
    std::make_shared<planners::SimplePlannerLVSMoveProfile>(),
    std::make_shared<planners::SimplePlannerLVSAssignMoveProfile>(),
    std::make_shared<planners::SimplePlannerLVSAssignNoIKMoveProfile>(),
    std::make_shared<planners::SimplePlannerLVSNoIKMoveProfile>(),
    std::make_shared<tesseract::task_composer::MinLengthProfile>(),
    std::make_shared<tesseract::task_composer::ContactCheckProfile>(),
    std::make_shared<tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile>(),
    std::make_shared<tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile>(),
  };
}

std::size_t alternativesIn(const msgs::ProfilePoly& poly)
{
  return poly.trajopt_default_move.size() + poly.trajopt_default_composite.size() + poly.trajopt_osqp_solver.size() +
         poly.trajopt_ifopt_default_move.size() + poly.trajopt_ifopt_default_composite.size() +
         poly.trajopt_ifopt_osqp_solver.size() + poly.ompl_real_vector_move.size() +
         poly.descartes_default_move_float.size() + poly.descartes_default_move_double.size() +
         poly.descartes_ladder_graph_solver_float.size() + poly.descartes_ladder_graph_solver_double.size() +
         poly.simple_fixed_size.size() + poly.simple_fixed_size_assign.size() +
         poly.simple_fixed_size_assign_no_ik.size() + poly.simple_lvs.size() + poly.simple_lvs_assign.size() +
         poly.simple_lvs_assign_no_ik.size() + poly.simple_lvs_no_ik.size() + poly.min_length.size() +
         poly.contact_check.size() + poly.iterative_spline_composite.size() + poly.iterative_spline_move.size();
}
}  // namespace

TEST(PipelineProfilePoly, EveryProfileFillsExactlyOneAlternativeAndComesBackAsTheSameClass)
{
  const auto profiles = allProfiles();
  ASSERT_EQ(profiles.size(), 22U);
  for (const auto& profile : profiles)
  {
    const auto poly = conv::toMsg(*profile);
    EXPECT_EQ(alternativesIn(poly), 1U) << typeid(*profile).name();
    const auto back = conv::fromMsg(poly);
    ASSERT_NE(back, nullptr);
    EXPECT_EQ(typeid(*back), typeid(*profile));
    EXPECT_EQ(poly, conv::toMsg(*back)) << typeid(*profile).name();
  }
}

TEST(PipelineProfilePoly, DictionaryRoundTripKeepsAllProfilesUnderOneNameApart)
{
  // Move, composite and solver profiles of one planner share a namespace and name; Descartes
  // float and double share a name too. Only the Simple planner classes exclude each other.
  tesseract::common::ProfileDictionary input;
  input.addProfile("TrajOptMotionPlannerTask", "X", std::make_shared<planners::TrajOptDefaultMoveProfile>());
  input.addProfile("TrajOptMotionPlannerTask", "X", std::make_shared<planners::TrajOptDefaultCompositeProfile>());
  input.addProfile("TrajOptMotionPlannerTask", "X", std::make_shared<planners::TrajOptOSQPSolverProfile>());
  input.addProfile("DescartesMotionPlannerTask", "X", std::make_shared<planners::DescartesDefaultMoveProfile<float>>());
  input.addProfile("DescartesMotionPlannerTask", "X", std::make_shared<planners::DescartesDefaultMoveProfile<double>>());
  input.addProfile(
      "DescartesMotionPlannerTask", "X", std::make_shared<planners::DescartesLadderGraphSolverProfile<float>>());
  input.addProfile("SimpleMotionPlannerTask", "X", std::make_shared<planners::SimplePlannerLVSNoIKMoveProfile>());
  input.addProfile("MinLengthTask", "X", std::make_shared<tesseract::task_composer::MinLengthProfile>(30));
  input.addProfile("DiscreteContactCheckTask", "X", std::make_shared<tesseract::task_composer::ContactCheckProfile>());
  input.addProfile(
      "IterativeSplineParameterizationTask",
      "X",
      std::make_shared<tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile>(0.2, 0.2));
  input.addProfile(
      "IterativeSplineParameterizationTask",
      "X",
      std::make_shared<tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile>(0.2, 0.2));

  const auto msg = conv::toMsg(input);
  ASSERT_EQ(msg.entries.size(), 11U);
  const auto output = conv::fromMsg(msg);
  EXPECT_EQ(msg, conv::toMsg(output));

  const auto isp_move =
      output.getProfile<tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile>(
          "IterativeSplineParameterizationTask", "X");
  ASSERT_NE(isp_move, nullptr);
  EXPECT_DOUBLE_EQ(isp_move->max_velocity_scaling_factor, 0.2);
  // The float and double Descartes profiles are separate entries.
  EXPECT_NE(output.getProfile<planners::DescartesMoveProfile<float>>("DescartesMotionPlannerTask", "X"), nullptr);
  EXPECT_NE(output.getProfile<planners::DescartesMoveProfile<double>>("DescartesMotionPlannerTask", "X"), nullptr);
  // The Simple planner finds its profile through the shared base class.
  EXPECT_NE(output.getProfile<planners::SimplePlannerMoveProfile>("SimpleMotionPlannerTask", "X"), nullptr);
}

TEST(PipelineProfilePoly, TwoSimplePlannerClassesUnderOneNameAreRejected)
{
  msgs::ProfileDictionary msg;
  msgs::ProfileEntry first;
  first.profile_namespace = "SimpleMotionPlannerTask";
  first.profile_name = "X";
  first.profile.simple_lvs.emplace_back();
  msgs::ProfileEntry second = first;
  second.profile.simple_lvs.clear();
  second.profile.simple_fixed_size.emplace_back();
  msg.entries = { first, second };
  EXPECT_THROW(conv::fromMsg(msg), std::invalid_argument);
}

TEST(PipelineProfilePoly, RejectsMoreThanOneAlternative)
{
  msgs::ProfilePoly poly;
  poly.min_length.emplace_back();
  poly.contact_check.emplace_back();
  EXPECT_THROW(conv::fromMsg(poly), std::invalid_argument);
  poly.contact_check.clear();
  poly.descartes_default_move_float.emplace_back();
  EXPECT_THROW(conv::fromMsg(poly), std::invalid_argument);
}

namespace
{
template <typename T>
const T& deref(const std::shared_ptr<T>& pointer)
{
  return *pointer;
}
template <typename T>
const T& deref(const T& value)
{
  return value;
}

/// A message left entirely at its .msg defaults must convert to exactly the object Tesseract
/// builds by default. Reports every mismatch instead of stopping at the first.
template <typename Convert, typename Default>
void expectDefault(const char* name, Convert convert, const Default& tesseract_default)
{
  try
  {
    const auto converted = convert();
    EXPECT_TRUE(deref(converted) == tesseract_default) << name << ": the default message differs from Tesseract's default";
  }
  catch (const std::exception& error)
  {
    ADD_FAILURE() << name << ": converting the default message threw: " << error.what();
  }
}

/// Same, for OMPL configurators, which have no operator==: compare their messages instead.
template <typename Convert, typename Default>
void expectDefaultViaMsg(const char* name, Convert convert, const Default& tesseract_default)
{
  try
  {
    const auto converted = convert();
    EXPECT_TRUE(conv::toMsg(deref(converted)) == conv::toMsg(tesseract_default))
        << name << ": the default message differs from Tesseract's default";
  }
  catch (const std::exception& error)
  {
    ADD_FAILURE() << name << ": converting the default message threw: " << error.what();
  }
}
}  // namespace

// Every message type a client can send, left at its defaults, must give Tesseract's own default.
// This is what makes "send nothing / send only some fields" mean "use the Tesseract default".
TEST(DefaultsAudit, EveryMessageAtItsDefaultsEqualsTheTesseractDefault)
{
  using namespace tesseract_planning_profile_msgs::msg;
  namespace tp = tesseract::motion_planners;

  // Shared building blocks.
  expectDefault("ContactRequest", [] { return conv::fromMsg(ContactRequest()); }, tesseract::collision::ContactRequest());
  expectDefault("CollisionCheckConfig", [] { return conv::fromMsg(CollisionCheckConfig()); },
                tesseract::collision::CollisionCheckConfig());
  expectDefault("ContactManagerConfig", [] { return conv::fromMsg(ContactManagerConfig()); },
                tesseract::collision::ContactManagerConfig());
  expectDefault("CollisionCoeffData", [] { return conv::fromMsg(CollisionCoeffData()); }, trajopt_common::CollisionCoeffData());
  expectDefault("TrajOptCollisionConfig", [] { return conv::fromMsg(TrajOptCollisionConfig()); },
                trajopt_common::TrajOptCollisionConfig());
  expectDefault("TrajOptCartesianWaypointConfig", [] { return conv::fromMsg(TrajOptCartesianWaypointConfig()); },
                tp::TrajOptCartesianWaypointConfig());
  expectDefault("TrajOptJointWaypointConfig", [] { return conv::fromMsg(TrajOptJointWaypointConfig()); },
                tp::TrajOptJointWaypointConfig());

  // TrajOpt.
  expectDefault("TrajOptDefaultMoveProfile", [] { return conv::fromMsg(TrajOptDefaultMoveProfile()); },
                tp::TrajOptDefaultMoveProfile());
  expectDefault("TrajOptDefaultCompositeProfile", [] { return conv::fromMsg(TrajOptDefaultCompositeProfile()); },
                tp::TrajOptDefaultCompositeProfile());

  // OMPL.
  expectDefault("OMPLSolverConfig", [] { return conv::fromMsg(OMPLSolverConfig()); }, tp::OMPLSolverConfig());
  expectDefault("OMPLRealVectorMoveProfile", [] { return conv::fromMsg(OMPLRealVectorMoveProfile()); },
                tp::OMPLRealVectorMoveProfile());
  // The configs the OMPL profile embeds: a config a client sends starts from the message defaults, so
  // those must equal what the OMPL profile itself holds, not only the bare struct's defaults.
  expectDefault("OMPLRealVectorMoveProfile.collision_check_config", [] { return conv::fromMsg(CollisionCheckConfig()); },
                tp::OMPLRealVectorMoveProfile().collision_check_config);
  expectDefault("OMPLRealVectorMoveProfile.contact_manager_config", [] { return conv::fromMsg(ContactManagerConfig()); },
                tp::OMPLRealVectorMoveProfile().contact_manager_config);
  expectDefaultViaMsg("BiTRRTConfigurator", [] { return conv::fromMsg(BiTRRTConfigurator()); }, tp::BiTRRTConfigurator());
  expectDefaultViaMsg("BKPIECE1Configurator", [] { return conv::fromMsg(BKPIECE1Configurator()); }, tp::BKPIECE1Configurator());
  expectDefaultViaMsg("ESTConfigurator", [] { return conv::fromMsg(ESTConfigurator()); }, tp::ESTConfigurator());
  expectDefaultViaMsg("KPIECE1Configurator", [] { return conv::fromMsg(KPIECE1Configurator()); }, tp::KPIECE1Configurator());
  expectDefaultViaMsg("LazyPRMstarConfigurator", [] { return conv::fromMsg(LazyPRMstarConfigurator()); },
                tp::LazyPRMstarConfigurator());
  expectDefaultViaMsg("LBKPIECE1Configurator", [] { return conv::fromMsg(LBKPIECE1Configurator()); }, tp::LBKPIECE1Configurator());
  expectDefaultViaMsg("PRMConfigurator", [] { return conv::fromMsg(PRMConfigurator()); }, tp::PRMConfigurator());
  expectDefaultViaMsg("PRMstarConfigurator", [] { return conv::fromMsg(PRMstarConfigurator()); }, tp::PRMstarConfigurator());
  expectDefaultViaMsg("RRTConfigurator", [] { return conv::fromMsg(RRTConfigurator()); }, tp::RRTConfigurator());
  expectDefaultViaMsg("RRTConnectConfigurator", [] { return conv::fromMsg(RRTConnectConfigurator()); }, tp::RRTConnectConfigurator());
  expectDefaultViaMsg("RRTstarConfigurator", [] { return conv::fromMsg(RRTstarConfigurator()); }, tp::RRTstarConfigurator());
  expectDefaultViaMsg("SBLConfigurator", [] { return conv::fromMsg(SBLConfigurator()); }, tp::SBLConfigurator());
  expectDefaultViaMsg("SPARSConfigurator", [] { return conv::fromMsg(SPARSConfigurator()); }, tp::SPARSConfigurator());
  expectDefaultViaMsg("TRRTConfigurator", [] { return conv::fromMsg(TRRTConfigurator()); }, tp::TRRTConfigurator());
}

// The client's shipped planner_profiles.yaml is sent with every request. Its DEFAULT entries must
// leave Tesseract's behaviour unchanged. The file is serialized by the client's own loader:
//   SHIPPED_PROFILES_CDR=<file> ./test_pipeline_profile_conversions
// (without the variable the test is skipped).
TEST(ShippedProfiles, DefaultEntriesEqualTheTesseractDefaults)
{
  const char* path = std::getenv("SHIPPED_PROFILES_CDR");
  if (path == nullptr)
    GTEST_SKIP() << "SHIPPED_PROFILES_CDR is not set";

  std::ifstream file(path, std::ios::binary);
  ASSERT_TRUE(file.good()) << path;
  const std::vector<char> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  rclcpp::SerializedMessage serialized(bytes.size());
  std::copy(bytes.begin(), bytes.end(), serialized.get_rcl_serialized_message().buffer);
  serialized.get_rcl_serialized_message().buffer_length = bytes.size();

  msgs::ProfileDictionary shipped;
  rclcpp::Serialization<msgs::ProfileDictionary>().deserialize_message(&serialized, &shipped);
  ASSERT_FALSE(shipped.entries.empty());

  std::size_t checked = 0;
  for (const auto& entry : shipped.entries)
  {
    if (entry.profile_name != "DEFAULT")
      continue;
    const auto loaded = conv::fromMsg(entry.profile);
    bool found = false;
    for (const auto& reference : allProfiles())
    {
      if (typeid(*reference) != typeid(*loaded))
        continue;
      found = true;
      ++checked;
      EXPECT_TRUE(conv::toMsg(*loaded) == conv::toMsg(*reference))
          << entry.profile_namespace << "/DEFAULT (" << typeid(*loaded).name()
          << ") differs from the Tesseract default";
    }
    EXPECT_TRUE(found) << entry.profile_namespace << "/DEFAULT has no reference default";
  }
  EXPECT_GT(checked, 0U);
}
