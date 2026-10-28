#include <tesseract_planning_conversions/profile_conversions.hpp>

#include <tesseract_rosutils/conversions.h>

#include "optional_fields.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// Conversions of the profiles read by the non-planner steps of a pipeline and by the
// planners other than OMPL and TrajOpt (see ProfilePoly.msg for the full list). The
// profile-level dispatch lives in profile_conversions.cpp.
namespace tesseract_planning_conversions
{
namespace
{
namespace profile_msgs = tesseract_planning_profile_msgs::msg;
namespace planners = tesseract::motion_planners;

using detail::assignIfPresent;
using detail::hasArray;
using detail::optionalElement;
using detail::optionalMessage;

constexpr double LOWEST = std::numeric_limits<double>::lowest();
constexpr double HIGHEST = std::numeric_limits<double>::max();

std::vector<double> toStdVector(const Eigen::VectorXd& values)
{
  std::vector<double> output(static_cast<std::size_t>(values.size()));
  if (!output.empty())
    std::copy_n(values.data(), values.size(), output.begin());
  return output;
}

void requireFinite(double value, const std::string& field)
{
  if (!std::isfinite(value))
    throw std::invalid_argument(field + " must be finite");
}

void requirePositive(double value, const std::string& field)
{
  if (!std::isfinite(value) || value <= 0.0)
    throw std::invalid_argument(field + " must be positive");
}

void requireNonNegative(double value, const std::string& field)
{
  if (!std::isfinite(value) || value < 0.0)
    throw std::invalid_argument(field + " must not be negative");
}

void requireScalingFactor(double value, const std::string& field)
{
  // The time parameterization task rejects anything else when it runs.
  if (!std::isfinite(value) || value <= 0.0 || value > 1.0)
    throw std::invalid_argument(field + " must be in (0, 1]");
}

/// An optional double is a sequence of at most one element (a rosidl BoundedVector): empty keeps
/// the Tesseract default.
template <typename Field>
Field optionalToMsg(double value, double tesseract_default)
{
  Field field;
  if (value != tesseract_default)
    field.push_back(value);
  return field;
}

template <typename Field>
double optionalFromMsg(const Field& field, double tesseract_default, const std::string& name)
{
  if (field.empty())
    return tesseract_default;
  if (field.size() != 1)
    throw std::invalid_argument(name + " must contain at most one value");
  requireFinite(field.front(), name);
  return field.front();
}

/// Overwrite `target` with an optional field after `check(value, name)` accepted it.
template <typename Target, typename Field, typename Check>
void applyValue(Target& target, const Field& field, const std::string& name, Check&& check)
{
  if (const auto value = optionalElement(field, name))
  {
    check(*value, name);
    target = static_cast<Target>(*value);
  }
}

void applyEigen(Eigen::VectorXd& target, const std::vector<double>& field)
{
  if (!field.empty())
    target = tesseract_rosutils::toEigen(field);
}

planners::TrajOptIfoptCartesianWaypointConfig fromMsgIfoptCartesian(const profile_msgs::TrajOptCartesianWaypointConfig& msg)
{
  const auto config = fromMsg(msg);
  planners::TrajOptIfoptCartesianWaypointConfig output;
  output.enabled = config.enabled;
  output.use_tolerance_override = config.use_tolerance_override;
  output.lower_tolerance = config.lower_tolerance;
  output.upper_tolerance = config.upper_tolerance;
  output.coeff = config.coeff;
  return output;
}

profile_msgs::TrajOptCartesianWaypointConfig toMsgIfoptCartesian(const planners::TrajOptIfoptCartesianWaypointConfig& config)
{
  planners::TrajOptCartesianWaypointConfig input;
  input.enabled = config.enabled;
  input.use_tolerance_override = config.use_tolerance_override;
  input.lower_tolerance = config.lower_tolerance;
  input.upper_tolerance = config.upper_tolerance;
  input.coeff = config.coeff;
  return toMsg(input);
}

planners::TrajOptIfoptJointWaypointConfig fromMsgIfoptJoint(const profile_msgs::TrajOptJointWaypointConfig& msg)
{
  const auto config = fromMsg(msg);
  planners::TrajOptIfoptJointWaypointConfig output;
  output.enabled = config.enabled;
  output.use_tolerance_override = config.use_tolerance_override;
  output.lower_tolerance = config.lower_tolerance;
  output.upper_tolerance = config.upper_tolerance;
  output.coeff = config.coeff;
  return output;
}

profile_msgs::TrajOptJointWaypointConfig toMsgIfoptJoint(const planners::TrajOptIfoptJointWaypointConfig& config)
{
  planners::TrajOptJointWaypointConfig input;
  input.enabled = config.enabled;
  input.use_tolerance_override = config.use_tolerance_override;
  input.lower_tolerance = config.lower_tolerance;
  input.upper_tolerance = config.upper_tolerance;
  input.coeff = config.coeff;
  return toMsg(input);
}

/// The shape of the two SQP parameter structs that this file validates.
template <typename Params>
void checkSqpCommon(const Params& p, int max_iterations, double trust_box_size)
{
  requireNonNegative(p.improve_ratio_threshold, "improve_ratio_threshold");
  requireNonNegative(p.min_trust_box_size, "min_trust_box_size");
  requireNonNegative(p.min_approx_improve, "min_approx_improve");
  if (max_iterations <= 0)
    throw std::invalid_argument("the maximum number of iterations must be positive");
  requirePositive(p.trust_shrink_ratio, "trust_shrink_ratio");
  requirePositive(p.trust_expand_ratio, "trust_expand_ratio");
  requireNonNegative(p.cnt_tolerance, "cnt_tolerance");
  requireNonNegative(p.max_merit_coeff_increases, "max_merit_coeff_increases");
  if (p.max_qp_solver_failures < 0)
    throw std::invalid_argument("max_qp_solver_failures must not be negative");
  requirePositive(p.merit_coeff_increase_ratio, "merit_coeff_increase_ratio");
  requirePositive(p.initial_merit_error_coeff, "initial_merit_error_coeff");
  requirePositive(trust_box_size, "the initial trust box size");
}

void checkOptionalCommon(double min_approx_improve_frac, double max_time)
{
  if (std::isnan(min_approx_improve_frac))
    throw std::invalid_argument("min_approx_improve_frac must not be NaN");
  if (std::isnan(max_time) || max_time <= 0.0)
    throw std::invalid_argument("max_time must be positive");
}

template <typename Msg, typename Config>
Msg simpleFixedSizeToMsg(const Config& profile)
{
  Msg msg;
  msg.freespace_steps = { profile.freespace_steps };
  msg.linear_steps = { profile.linear_steps };
  return msg;
}

template <typename Msg, typename Config>
Msg simpleLvsToMsg(const Config& profile)
{
  Msg msg;
  msg.state_longest_valid_segment_length = { profile.state_longest_valid_segment_length };
  msg.translation_longest_valid_segment_length = { profile.translation_longest_valid_segment_length };
  msg.rotation_longest_valid_segment_length = { profile.rotation_longest_valid_segment_length };
  msg.min_steps = { profile.min_steps };
  msg.max_steps = { profile.max_steps };
  return msg;
}
}  // namespace

// --------------------------------------------------------------------------------------
// OSQP and SQP parameters
// --------------------------------------------------------------------------------------

profile_msgs::OSQPSolverSettings toMsg(const OSQPSettings& settings)
{
  profile_msgs::OSQPSolverSettings msg;
  msg.rho = { static_cast<double>(settings.rho) };
  msg.sigma = { static_cast<double>(settings.sigma) };
  msg.alpha = { static_cast<double>(settings.alpha) };
  msg.scaling = { static_cast<std::int32_t>(settings.scaling) };
  msg.adaptive_rho = { static_cast<std::int32_t>(settings.adaptive_rho) };
  msg.adaptive_rho_interval = { static_cast<std::int32_t>(settings.adaptive_rho_interval) };
  msg.adaptive_rho_fraction = { static_cast<double>(settings.adaptive_rho_fraction) };
  msg.adaptive_rho_tolerance = { static_cast<double>(settings.adaptive_rho_tolerance) };
  msg.max_iter = { static_cast<std::int32_t>(settings.max_iter) };
  msg.eps_abs = { static_cast<double>(settings.eps_abs) };
  msg.eps_rel = { static_cast<double>(settings.eps_rel) };
  msg.eps_prim_inf = { static_cast<double>(settings.eps_prim_inf) };
  msg.eps_dual_inf = { static_cast<double>(settings.eps_dual_inf) };
  msg.scaled_termination = { settings.scaled_termination != 0 };
  msg.check_termination = { static_cast<std::int32_t>(settings.check_termination) };
  msg.check_dualgap = { settings.check_dualgap != 0 };
  msg.time_limit = { static_cast<double>(settings.time_limit) };
  msg.polishing = { settings.polishing != 0 };
  msg.delta = { static_cast<double>(settings.delta) };
  msg.polish_refine_iter = { static_cast<std::int32_t>(settings.polish_refine_iter) };
  msg.verbose = { settings.verbose != 0 };
  msg.warm_starting = { settings.warm_starting != 0 };
  return msg;
}

namespace
{
/// Overwrite the OSQP settings the message carries. The checks follow OSQP's own settings validation, so a
/// bad value is reported when the request is validated instead of as a solver failure in the middle of a plan.
void applyMsg(OSQPSettings& settings, const profile_msgs::OSQPSolverSettings& msg)
{
  applyValue(settings.rho, msg.rho, "rho", [](double v, const std::string& n) { requirePositive(v, n); });
  applyValue(settings.sigma, msg.sigma, "sigma", [](double v, const std::string& n) { requirePositive(v, n); });
  applyValue(settings.alpha, msg.alpha, "alpha", [](double v, const std::string&) {
    if (!std::isfinite(v) || v <= 0.0 || v >= 2.0)
      throw std::invalid_argument("alpha must be in (0, 2)");
  });
  applyValue(settings.scaling, msg.scaling, "scaling", [](int v, const std::string&) {
    if (v < 0)
      throw std::invalid_argument("scaling must not be negative");
  });
  applyValue(settings.adaptive_rho, msg.adaptive_rho, "adaptive_rho", [](int v, const std::string&) {
    if (v < 0 || v > 3)
      throw std::invalid_argument("adaptive_rho must be 0 (off), 1 (iterations), 2 (time) or 3 (KKT error)");
  });
  applyValue(settings.adaptive_rho_interval, msg.adaptive_rho_interval, "adaptive_rho_interval", [](int v, const std::string&) {
    if (v < 0)
      throw std::invalid_argument("adaptive_rho_interval must not be negative");
  });
  applyValue(settings.adaptive_rho_fraction, msg.adaptive_rho_fraction, "adaptive_rho_fraction", [](double v, const std::string& n) { requirePositive(v, n); });
  applyValue(settings.adaptive_rho_tolerance, msg.adaptive_rho_tolerance, "adaptive_rho_tolerance", [](double v, const std::string&) {
    if (!std::isfinite(v) || v < 1.0)
      throw std::invalid_argument("adaptive_rho_tolerance must be at least 1");
  });
  applyValue(settings.max_iter, msg.max_iter, "max_iter", [](int v, const std::string&) {
    if (v <= 0)
      throw std::invalid_argument("max_iter must be positive");
  });
  applyValue(settings.eps_abs, msg.eps_abs, "eps_abs", [](double v, const std::string& n) { requireNonNegative(v, n); });
  applyValue(settings.eps_rel, msg.eps_rel, "eps_rel", [](double v, const std::string& n) { requireNonNegative(v, n); });
  applyValue(settings.eps_prim_inf, msg.eps_prim_inf, "eps_prim_inf", [](double v, const std::string& n) { requirePositive(v, n); });
  applyValue(settings.eps_dual_inf, msg.eps_dual_inf, "eps_dual_inf", [](double v, const std::string& n) { requirePositive(v, n); });
  applyValue(settings.scaled_termination, msg.scaled_termination, "scaled_termination", [](bool, const std::string&) {});
  applyValue(settings.check_termination, msg.check_termination, "check_termination", [](int v, const std::string&) {
    if (v < 0)
      throw std::invalid_argument("check_termination must not be negative");
  });
  applyValue(settings.check_dualgap, msg.check_dualgap, "check_dualgap", [](bool, const std::string&) {});
  applyValue(settings.time_limit, msg.time_limit, "time_limit", [](double v, const std::string& n) { requireNonNegative(v, n); });
  applyValue(settings.polishing, msg.polishing, "polishing", [](bool, const std::string&) {});
  applyValue(settings.delta, msg.delta, "delta", [](double v, const std::string& n) { requirePositive(v, n); });
  applyValue(settings.polish_refine_iter, msg.polish_refine_iter, "polish_refine_iter", [](int v, const std::string&) {
    if (v < 0)
      throw std::invalid_argument("polish_refine_iter must not be negative");
  });
  applyValue(settings.verbose, msg.verbose, "verbose", [](bool, const std::string&) {});
  applyValue(settings.warm_starting, msg.warm_starting, "warm_starting", [](bool, const std::string&) {});

  // Checked on the final values: either one may come from the Tesseract default.
  if (settings.eps_abs == 0.0 && settings.eps_rel == 0.0)
    throw std::invalid_argument("eps_abs and eps_rel must not both be zero");
}

/// Overwrite the SQP parameters the message carries, then check the whole set.
void applyMsg(sco::BasicTrustRegionSQPParameters& parameters, const profile_msgs::TrajOptSQPParameters& msg)
{
  assignIfPresent(parameters.improve_ratio_threshold, msg.improve_ratio_threshold, "improve_ratio_threshold");
  assignIfPresent(parameters.min_trust_box_size, msg.min_trust_box_size, "min_trust_box_size");
  assignIfPresent(parameters.min_approx_improve, msg.min_approx_improve, "min_approx_improve");
  parameters.min_approx_improve_frac =
      optionalFromMsg(msg.min_approx_improve_frac, parameters.min_approx_improve_frac, "min_approx_improve_frac");
  assignIfPresent(parameters.max_iter, msg.max_iter, "max_iter");
  assignIfPresent(parameters.trust_shrink_ratio, msg.trust_shrink_ratio, "trust_shrink_ratio");
  assignIfPresent(parameters.trust_expand_ratio, msg.trust_expand_ratio, "trust_expand_ratio");
  assignIfPresent(parameters.cnt_tolerance, msg.cnt_tolerance, "cnt_tolerance");
  assignIfPresent(parameters.max_merit_coeff_increases, msg.max_merit_coeff_increases, "max_merit_coeff_increases");
  assignIfPresent(parameters.max_qp_solver_failures, msg.max_qp_solver_failures, "max_qp_solver_failures");
  assignIfPresent(parameters.merit_coeff_increase_ratio, msg.merit_coeff_increase_ratio, "merit_coeff_increase_ratio");
  parameters.max_time = optionalFromMsg(msg.max_time, parameters.max_time, "max_time");
  assignIfPresent(parameters.initial_merit_error_coeff, msg.initial_merit_error_coeff, "initial_merit_error_coeff");
  assignIfPresent(parameters.inflate_constraints_individually, msg.inflate_constraints_individually, "inflate_constraints_individually");
  assignIfPresent(parameters.trust_box_size, msg.trust_box_size, "trust_box_size");
  assignIfPresent(parameters.num_threads, msg.num_threads, "num_threads");

  checkSqpCommon(parameters, parameters.max_iter, parameters.trust_box_size);
  checkOptionalCommon(parameters.min_approx_improve_frac, parameters.max_time);
  if (parameters.num_threads < 0)
    throw std::invalid_argument("num_threads must not be negative");
}

void applyMsg(trajopt_sqp::SQPParameters& parameters, const profile_msgs::TrajOptIfoptSQPParameters& msg)
{
  assignIfPresent(parameters.improve_ratio_threshold, msg.improve_ratio_threshold, "improve_ratio_threshold");
  assignIfPresent(parameters.min_trust_box_size, msg.min_trust_box_size, "min_trust_box_size");
  assignIfPresent(parameters.min_approx_improve, msg.min_approx_improve, "min_approx_improve");
  parameters.min_approx_improve_frac =
      optionalFromMsg(msg.min_approx_improve_frac, parameters.min_approx_improve_frac, "min_approx_improve_frac");
  assignIfPresent(parameters.max_iterations, msg.max_iterations, "max_iterations");
  assignIfPresent(parameters.trust_shrink_ratio, msg.trust_shrink_ratio, "trust_shrink_ratio");
  assignIfPresent(parameters.trust_expand_ratio, msg.trust_expand_ratio, "trust_expand_ratio");
  assignIfPresent(parameters.cnt_tolerance, msg.cnt_tolerance, "cnt_tolerance");
  assignIfPresent(parameters.max_merit_coeff_increases, msg.max_merit_coeff_increases, "max_merit_coeff_increases");
  assignIfPresent(parameters.max_qp_solver_failures, msg.max_qp_solver_failures, "max_qp_solver_failures");
  assignIfPresent(parameters.merit_coeff_increase_ratio, msg.merit_coeff_increase_ratio, "merit_coeff_increase_ratio");
  parameters.max_time = optionalFromMsg(msg.max_time, parameters.max_time, "max_time");
  assignIfPresent(parameters.initial_merit_error_coeff, msg.initial_merit_error_coeff, "initial_merit_error_coeff");
  assignIfPresent(parameters.inflate_constraints_individually, msg.inflate_constraints_individually, "inflate_constraints_individually");
  assignIfPresent(parameters.initial_trust_box_size, msg.initial_trust_box_size, "initial_trust_box_size");

  checkSqpCommon(parameters, parameters.max_iterations, parameters.initial_trust_box_size);
  checkOptionalCommon(parameters.min_approx_improve_frac, parameters.max_time);
}
}  // namespace

profile_msgs::TrajOptSQPParameters toMsg(const sco::BasicTrustRegionSQPParameters& parameters)
{
  profile_msgs::TrajOptSQPParameters msg;
  msg.improve_ratio_threshold = { parameters.improve_ratio_threshold };
  msg.min_trust_box_size = { parameters.min_trust_box_size };
  msg.min_approx_improve = { parameters.min_approx_improve };
  msg.min_approx_improve_frac = optionalToMsg<decltype(msg.min_approx_improve_frac)>(parameters.min_approx_improve_frac, LOWEST);
  msg.max_iter = { parameters.max_iter };
  msg.trust_shrink_ratio = { parameters.trust_shrink_ratio };
  msg.trust_expand_ratio = { parameters.trust_expand_ratio };
  msg.cnt_tolerance = { parameters.cnt_tolerance };
  msg.max_merit_coeff_increases = { parameters.max_merit_coeff_increases };
  msg.max_qp_solver_failures = { parameters.max_qp_solver_failures };
  msg.merit_coeff_increase_ratio = { parameters.merit_coeff_increase_ratio };
  msg.max_time = optionalToMsg<decltype(msg.max_time)>(parameters.max_time, HIGHEST);
  msg.initial_merit_error_coeff = { parameters.initial_merit_error_coeff };
  msg.inflate_constraints_individually = { parameters.inflate_constraints_individually };
  msg.trust_box_size = { parameters.trust_box_size };
  msg.num_threads = { parameters.num_threads };
  return msg;
}

sco::BasicTrustRegionSQPParameters fromMsg(const profile_msgs::TrajOptSQPParameters& msg)
{
  sco::BasicTrustRegionSQPParameters parameters;
  applyMsg(parameters, msg);
  return parameters;
}

profile_msgs::TrajOptIfoptSQPParameters toMsg(const trajopt_sqp::SQPParameters& parameters)
{
  profile_msgs::TrajOptIfoptSQPParameters msg;
  msg.improve_ratio_threshold = { parameters.improve_ratio_threshold };
  msg.min_trust_box_size = { parameters.min_trust_box_size };
  msg.min_approx_improve = { parameters.min_approx_improve };
  msg.min_approx_improve_frac = optionalToMsg<decltype(msg.min_approx_improve_frac)>(parameters.min_approx_improve_frac, LOWEST);
  msg.max_iterations = { parameters.max_iterations };
  msg.trust_shrink_ratio = { parameters.trust_shrink_ratio };
  msg.trust_expand_ratio = { parameters.trust_expand_ratio };
  msg.cnt_tolerance = { parameters.cnt_tolerance };
  msg.max_merit_coeff_increases = { parameters.max_merit_coeff_increases };
  msg.max_qp_solver_failures = { parameters.max_qp_solver_failures };
  msg.merit_coeff_increase_ratio = { parameters.merit_coeff_increase_ratio };
  msg.max_time = optionalToMsg<decltype(msg.max_time)>(parameters.max_time, HIGHEST);
  msg.initial_merit_error_coeff = { parameters.initial_merit_error_coeff };
  msg.inflate_constraints_individually = { parameters.inflate_constraints_individually };
  msg.initial_trust_box_size = { parameters.initial_trust_box_size };
  return msg;
}

trajopt_sqp::SQPParameters fromMsg(const profile_msgs::TrajOptIfoptSQPParameters& msg)
{
  trajopt_sqp::SQPParameters parameters;
  applyMsg(parameters, msg);
  return parameters;
}

// --------------------------------------------------------------------------------------
// TrajOpt solver profile and the TrajOpt IFOPT profiles
// --------------------------------------------------------------------------------------

profile_msgs::TrajOptOSQPSolverProfile toMsg(const planners::TrajOptOSQPSolverProfile& profile)
{
  profile_msgs::TrajOptOSQPSolverProfile msg;
  msg.opt_params = { toMsg(profile.opt_params) };
  msg.settings = { toMsg(profile.settings) };
  msg.update_workspace = { profile.update_workspace };
  return msg;
}

std::shared_ptr<planners::TrajOptOSQPSolverProfile> fromMsg(const profile_msgs::TrajOptOSQPSolverProfile& msg)
{
  // The constructor applies the OSQP settings Tesseract uses; the message overwrites the
  // fields it carries and the rest keep that value.
  auto profile = std::make_shared<planners::TrajOptOSQPSolverProfile>();
  if (const auto* opt_params = optionalMessage(msg.opt_params, "opt_params"))
    applyMsg(profile->opt_params, *opt_params);
  if (const auto* settings = optionalMessage(msg.settings, "settings"))
    applyMsg(profile->settings, *settings);
  assignIfPresent(profile->update_workspace, msg.update_workspace, "update_workspace");
  return profile;
}

profile_msgs::TrajOptIfoptDefaultMoveProfile toMsg(const planners::TrajOptIfoptDefaultMoveProfile& profile)
{
  // All four configs are written out; an omitted one only matters in the other direction.
  profile_msgs::TrajOptIfoptDefaultMoveProfile msg;
  msg.cartesian_cost_config = { toMsgIfoptCartesian(profile.cartesian_cost_config) };
  msg.cartesian_constraint_config = { toMsgIfoptCartesian(profile.cartesian_constraint_config) };
  msg.joint_cost_config = { toMsgIfoptJoint(profile.joint_cost_config) };
  msg.joint_constraint_config = { toMsgIfoptJoint(profile.joint_constraint_config) };
  return msg;
}

std::shared_ptr<planners::TrajOptIfoptDefaultMoveProfile> fromMsg(const profile_msgs::TrajOptIfoptDefaultMoveProfile& msg)
{
  // The default-constructed profile has the cost configs disabled; a config the message omits keeps that.
  // A config the message does carry replaces the profile's copy and starts from the plain config defaults,
  // so sending a cost config turns that cost on.
  auto profile = std::make_shared<planners::TrajOptIfoptDefaultMoveProfile>();
  if (const auto* config = optionalMessage(msg.cartesian_cost_config, "cartesian_cost_config"))
    profile->cartesian_cost_config = fromMsgIfoptCartesian(*config);
  if (const auto* config = optionalMessage(msg.cartesian_constraint_config, "cartesian_constraint_config"))
    profile->cartesian_constraint_config = fromMsgIfoptCartesian(*config);
  if (const auto* config = optionalMessage(msg.joint_cost_config, "joint_cost_config"))
    profile->joint_cost_config = fromMsgIfoptJoint(*config);
  if (const auto* config = optionalMessage(msg.joint_constraint_config, "joint_constraint_config"))
    profile->joint_constraint_config = fromMsgIfoptJoint(*config);
  return profile;
}

profile_msgs::TrajOptIfoptDefaultCompositeProfile toMsg(const planners::TrajOptIfoptDefaultCompositeProfile& profile)
{
  profile_msgs::TrajOptIfoptDefaultCompositeProfile msg;
  msg.collision_cost_config = { toMsg(profile.collision_cost_config) };
  msg.collision_constraint_config = { toMsg(profile.collision_constraint_config) };
  msg.smooth_velocities = { profile.smooth_velocities };
  msg.velocity_coeff = toStdVector(profile.velocity_coeff);
  msg.smooth_accelerations = { profile.smooth_accelerations };
  msg.acceleration_coeff = toStdVector(profile.acceleration_coeff);
  msg.smooth_jerks = { profile.smooth_jerks };
  msg.jerk_coeff = toStdVector(profile.jerk_coeff);
  return msg;
}

std::shared_ptr<planners::TrajOptIfoptDefaultCompositeProfile>
fromMsg(const profile_msgs::TrajOptIfoptDefaultCompositeProfile& msg)
{
  // Fields the message leaves out keep the default-constructed profile's values.
  auto profile = std::make_shared<planners::TrajOptIfoptDefaultCompositeProfile>();
  if (const auto* config = optionalMessage(msg.collision_cost_config, "collision_cost_config"))
    applyMsg(profile->collision_cost_config, *config);
  if (const auto* config = optionalMessage(msg.collision_constraint_config, "collision_constraint_config"))
    applyMsg(profile->collision_constraint_config, *config);
  assignIfPresent(profile->smooth_velocities, msg.smooth_velocities, "smooth_velocities");
  applyEigen(profile->velocity_coeff, msg.velocity_coeff);
  assignIfPresent(profile->smooth_accelerations, msg.smooth_accelerations, "smooth_accelerations");
  applyEigen(profile->acceleration_coeff, msg.acceleration_coeff);
  assignIfPresent(profile->smooth_jerks, msg.smooth_jerks, "smooth_jerks");
  applyEigen(profile->jerk_coeff, msg.jerk_coeff);
  return profile;
}

profile_msgs::TrajOptIfoptOSQPSolverProfile toMsg(const planners::TrajOptIfoptOSQPSolverProfile& profile)
{
  if (profile.qp_settings == nullptr || profile.qp_settings->getSettings() == nullptr)
    throw std::invalid_argument("TrajOptIfoptOSQPSolverProfile has no OSQP settings");

  profile_msgs::TrajOptIfoptOSQPSolverProfile msg;
  msg.opt_params = { toMsg(profile.opt_params) };
  msg.settings = { toMsg(*profile.qp_settings->getSettings()) };
  return msg;
}

std::shared_ptr<planners::TrajOptIfoptOSQPSolverProfile> fromMsg(const profile_msgs::TrajOptIfoptOSQPSolverProfile& msg)
{
  // The constructor creates the OSQP settings with the values Tesseract uses.
  auto profile = std::make_shared<planners::TrajOptIfoptOSQPSolverProfile>();
  if (profile->qp_settings == nullptr || profile->qp_settings->getSettings() == nullptr)
    throw std::invalid_argument("TrajOptIfoptOSQPSolverProfile has no OSQP settings");
  if (const auto* opt_params = optionalMessage(msg.opt_params, "opt_params"))
    applyMsg(profile->opt_params, *opt_params);
  if (const auto* settings = optionalMessage(msg.settings, "settings"))
    applyMsg(*profile->qp_settings->getSettings(), *settings);
  return profile;
}

// --------------------------------------------------------------------------------------
// Simple planner
// --------------------------------------------------------------------------------------

profile_msgs::SimplePlannerFixedSizeProfile toMsg(const planners::SimplePlannerFixedSizeMoveProfile& profile)
{
  return simpleFixedSizeToMsg<profile_msgs::SimplePlannerFixedSizeProfile>(profile);
}

profile_msgs::SimplePlannerFixedSizeProfile toMsg(const planners::SimplePlannerFixedSizeAssignMoveProfile& profile)
{
  return simpleFixedSizeToMsg<profile_msgs::SimplePlannerFixedSizeProfile>(profile);
}

profile_msgs::SimplePlannerFixedSizeProfile toMsg(const planners::SimplePlannerFixedSizeAssignNoIKMoveProfile& profile)
{
  return simpleFixedSizeToMsg<profile_msgs::SimplePlannerFixedSizeProfile>(profile);
}

template <typename ProfileT>
std::shared_ptr<ProfileT> fixedSizeProfileFromMsg(const profile_msgs::SimplePlannerFixedSizeProfile& msg)
{
  auto profile = std::make_shared<ProfileT>();
  applyValue(profile->freespace_steps, msg.freespace_steps, "freespace_steps", [](int v, const std::string&) {
    if (v <= 0)
      throw std::invalid_argument("freespace_steps must be positive");
  });
  applyValue(profile->linear_steps, msg.linear_steps, "linear_steps", [](int v, const std::string&) {
    if (v <= 0)
      throw std::invalid_argument("linear_steps must be positive");
  });
  return profile;
}

template std::shared_ptr<planners::SimplePlannerFixedSizeMoveProfile>
fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeMoveProfile>(const profile_msgs::SimplePlannerFixedSizeProfile&);
template std::shared_ptr<planners::SimplePlannerFixedSizeAssignMoveProfile>
fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeAssignMoveProfile>(
    const profile_msgs::SimplePlannerFixedSizeProfile&);
template std::shared_ptr<planners::SimplePlannerFixedSizeAssignNoIKMoveProfile>
fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeAssignNoIKMoveProfile>(
    const profile_msgs::SimplePlannerFixedSizeProfile&);

profile_msgs::SimplePlannerLVSProfile toMsg(const planners::SimplePlannerLVSMoveProfile& profile)
{
  return simpleLvsToMsg<profile_msgs::SimplePlannerLVSProfile>(profile);
}

profile_msgs::SimplePlannerLVSProfile toMsg(const planners::SimplePlannerLVSAssignMoveProfile& profile)
{
  return simpleLvsToMsg<profile_msgs::SimplePlannerLVSProfile>(profile);
}

profile_msgs::SimplePlannerLVSProfile toMsg(const planners::SimplePlannerLVSAssignNoIKMoveProfile& profile)
{
  return simpleLvsToMsg<profile_msgs::SimplePlannerLVSProfile>(profile);
}

profile_msgs::SimplePlannerLVSProfile toMsg(const planners::SimplePlannerLVSNoIKMoveProfile& profile)
{
  return simpleLvsToMsg<profile_msgs::SimplePlannerLVSProfile>(profile);
}

template <typename ProfileT>
std::shared_ptr<ProfileT> lvsProfileFromMsg(const profile_msgs::SimplePlannerLVSProfile& msg)
{
  auto profile = std::make_shared<ProfileT>();
  const auto positive = [](double v, const std::string& n) { requirePositive(v, n); };
  applyValue(profile->state_longest_valid_segment_length, msg.state_longest_valid_segment_length,
             "state_longest_valid_segment_length", positive);
  applyValue(profile->translation_longest_valid_segment_length, msg.translation_longest_valid_segment_length,
             "translation_longest_valid_segment_length", positive);
  applyValue(profile->rotation_longest_valid_segment_length, msg.rotation_longest_valid_segment_length,
             "rotation_longest_valid_segment_length", positive);
  applyValue(profile->min_steps, msg.min_steps, "min_steps", [](int v, const std::string&) {
    if (v < 1)
      throw std::invalid_argument("min_steps must be at least 1");
  });
  assignIfPresent(profile->max_steps, msg.max_steps, "max_steps");
  // Checked on the final values: either one may come from the Tesseract default.
  if (profile->max_steps < profile->min_steps)
    throw std::invalid_argument("max_steps must not be smaller than min_steps");
  return profile;
}

template std::shared_ptr<planners::SimplePlannerLVSMoveProfile>
lvsProfileFromMsg<planners::SimplePlannerLVSMoveProfile>(const profile_msgs::SimplePlannerLVSProfile&);
template std::shared_ptr<planners::SimplePlannerLVSAssignMoveProfile>
lvsProfileFromMsg<planners::SimplePlannerLVSAssignMoveProfile>(const profile_msgs::SimplePlannerLVSProfile&);
template std::shared_ptr<planners::SimplePlannerLVSAssignNoIKMoveProfile>
lvsProfileFromMsg<planners::SimplePlannerLVSAssignNoIKMoveProfile>(const profile_msgs::SimplePlannerLVSProfile&);
template std::shared_ptr<planners::SimplePlannerLVSNoIKMoveProfile>
lvsProfileFromMsg<planners::SimplePlannerLVSNoIKMoveProfile>(const profile_msgs::SimplePlannerLVSProfile&);

// --------------------------------------------------------------------------------------
// Descartes
// --------------------------------------------------------------------------------------

template <typename FloatType>
profile_msgs::DescartesDefaultMoveProfile toMsg(const planners::DescartesDefaultMoveProfile<FloatType>& profile)
{
  profile_msgs::DescartesDefaultMoveProfile msg;
  msg.target_pose_fixed = { profile.target_pose_fixed };
  for (Eigen::Index i = 0; i < 3; ++i)
    msg.target_pose_sample_axis.push_back(profile.target_pose_sample_axis[i]);
  msg.target_pose_sample_resolution = { profile.target_pose_sample_resolution };
  msg.target_pose_sample_min = { profile.target_pose_sample_min };
  msg.target_pose_sample_max = { profile.target_pose_sample_max };
  msg.manipulator_ik_solver = profile.manipulator_ik_solver;
  msg.allow_collision = { profile.allow_collision };
  msg.enable_collision = { profile.enable_collision };
  msg.vertex_contact_manager_config = { toMsg(profile.vertex_contact_manager_config) };
  msg.vertex_collision_check_config = { toMsg(profile.vertex_collision_check_config) };
  msg.enable_edge_collision = { profile.enable_edge_collision };
  msg.edge_contact_manager_config = { toMsg(profile.edge_contact_manager_config) };
  msg.edge_collision_check_config = { toMsg(profile.edge_collision_check_config) };
  msg.use_redundant_joint_solutions = { profile.use_redundant_joint_solutions };
  msg.debug = { profile.debug };
  return msg;
}

template <typename FloatType>
std::shared_ptr<planners::DescartesDefaultMoveProfile<FloatType>>
descartesMoveProfileFromMsg(const profile_msgs::DescartesDefaultMoveProfile& msg)
{
  // A default-constructed profile carries the Tesseract defaults (including an explicit
  // default margin of 0 for both contact manager configs); the message overwrites its fields.
  auto profile = std::make_shared<planners::DescartesDefaultMoveProfile<FloatType>>();
  assignIfPresent(profile->target_pose_fixed, msg.target_pose_fixed, "target_pose_fixed");
  if (hasArray(msg.target_pose_sample_axis, 3, "target_pose_sample_axis"))
  {
    const Eigen::Vector3d axis(msg.target_pose_sample_axis[0], msg.target_pose_sample_axis[1], msg.target_pose_sample_axis[2]);
    if (!axis.allFinite() || axis.norm() == 0.0)
      throw std::invalid_argument("target_pose_sample_axis must be a finite, non-zero vector");
    profile->target_pose_sample_axis = axis;
  }
  applyValue(profile->target_pose_sample_resolution, msg.target_pose_sample_resolution, "target_pose_sample_resolution",
             [](double v, const std::string& n) { requirePositive(v, n); });
  applyValue(profile->target_pose_sample_min, msg.target_pose_sample_min, "target_pose_sample_min",
             [](double v, const std::string& n) { requireFinite(v, n); });
  applyValue(profile->target_pose_sample_max, msg.target_pose_sample_max, "target_pose_sample_max",
             [](double v, const std::string& n) { requireFinite(v, n); });
  if (profile->target_pose_sample_max < profile->target_pose_sample_min)
    throw std::invalid_argument("target_pose_sample_max must not be smaller than target_pose_sample_min");
  if (!msg.manipulator_ik_solver.empty())
    profile->manipulator_ik_solver = msg.manipulator_ik_solver;
  assignIfPresent(profile->allow_collision, msg.allow_collision, "allow_collision");
  assignIfPresent(profile->enable_collision, msg.enable_collision, "enable_collision");
  // A contact manager config the message carries replaces the profile's copy and starts from the plain
  // config defaults (margin unset); an omitted one keeps the profile's explicit margin of 0.
  if (const auto* config = optionalMessage(msg.vertex_contact_manager_config, "vertex_contact_manager_config"))
    profile->vertex_contact_manager_config = fromMsg(*config);
  if (const auto* config = optionalMessage(msg.vertex_collision_check_config, "vertex_collision_check_config"))
    applyMsg(profile->vertex_collision_check_config, *config);
  assignIfPresent(profile->enable_edge_collision, msg.enable_edge_collision, "enable_edge_collision");
  if (const auto* config = optionalMessage(msg.edge_contact_manager_config, "edge_contact_manager_config"))
    profile->edge_contact_manager_config = fromMsg(*config);
  if (const auto* config = optionalMessage(msg.edge_collision_check_config, "edge_collision_check_config"))
    applyMsg(profile->edge_collision_check_config, *config);
  assignIfPresent(profile->use_redundant_joint_solutions, msg.use_redundant_joint_solutions, "use_redundant_joint_solutions");
  assignIfPresent(profile->debug, msg.debug, "debug");
  return profile;
}

template <typename FloatType>
profile_msgs::DescartesLadderGraphSolverProfile toMsg(const planners::DescartesLadderGraphSolverProfile<FloatType>& profile)
{
  profile_msgs::DescartesLadderGraphSolverProfile msg;
  msg.num_threads = { profile.num_threads };
  return msg;
}

template <typename FloatType>
std::shared_ptr<planners::DescartesLadderGraphSolverProfile<FloatType>>
descartesSolverProfileFromMsg(const profile_msgs::DescartesLadderGraphSolverProfile& msg)
{
  auto profile = std::make_shared<planners::DescartesLadderGraphSolverProfile<FloatType>>();
  applyValue(profile->num_threads, msg.num_threads, "num_threads", [](int v, const std::string&) {
    if (v <= 0)
      throw std::invalid_argument("num_threads must be positive");
  });
  return profile;
}

template profile_msgs::DescartesDefaultMoveProfile toMsg(const planners::DescartesDefaultMoveProfile<float>&);
template profile_msgs::DescartesDefaultMoveProfile toMsg(const planners::DescartesDefaultMoveProfile<double>&);
template std::shared_ptr<planners::DescartesDefaultMoveProfile<float>>
descartesMoveProfileFromMsg<float>(const profile_msgs::DescartesDefaultMoveProfile&);
template std::shared_ptr<planners::DescartesDefaultMoveProfile<double>>
descartesMoveProfileFromMsg<double>(const profile_msgs::DescartesDefaultMoveProfile&);
template profile_msgs::DescartesLadderGraphSolverProfile toMsg(const planners::DescartesLadderGraphSolverProfile<float>&);
template profile_msgs::DescartesLadderGraphSolverProfile toMsg(const planners::DescartesLadderGraphSolverProfile<double>&);
template std::shared_ptr<planners::DescartesLadderGraphSolverProfile<float>>
descartesSolverProfileFromMsg<float>(const profile_msgs::DescartesLadderGraphSolverProfile&);
template std::shared_ptr<planners::DescartesLadderGraphSolverProfile<double>>
descartesSolverProfileFromMsg<double>(const profile_msgs::DescartesLadderGraphSolverProfile&);

// --------------------------------------------------------------------------------------
// DiscreteContactCheckTask and time parameterization
// --------------------------------------------------------------------------------------

profile_msgs::ContactCheckProfile toMsg(const tesseract::task_composer::ContactCheckProfile& profile)
{
  profile_msgs::ContactCheckProfile msg;
  msg.contact_manager_config = { toMsg(profile.contact_manager_config) };
  msg.collision_check_config = { toMsg(profile.collision_check_config) };
  return msg;
}

std::shared_ptr<tesseract::task_composer::ContactCheckProfile> fromMsg(const profile_msgs::ContactCheckProfile& msg)
{
  // The default-constructed profile carries Tesseract's defaults for an omitted config.
  auto profile = std::make_shared<tesseract::task_composer::ContactCheckProfile>();
  if (const auto* config = optionalMessage(msg.contact_manager_config, "contact_manager_config"))
    profile->contact_manager_config = fromMsg(*config);
  if (const auto* config = optionalMessage(msg.collision_check_config, "collision_check_config"))
    profile->collision_check_config = fromMsg(*config);
  return profile;
}

profile_msgs::IterativeSplineParameterizationCompositeProfile
toMsg(const tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile& profile)
{
  if (profile.velocity_limits.cols() != 2 && profile.velocity_limits.size() != 0)
    throw std::invalid_argument("velocity_limits must have two columns");
  if (profile.acceleration_limits.cols() != 2 && profile.acceleration_limits.size() != 0)
    throw std::invalid_argument("acceleration_limits must have two columns");

  profile_msgs::IterativeSplineParameterizationCompositeProfile msg;
  msg.add_points = { profile.add_points };
  msg.override_limits = { profile.override_limits };
  for (Eigen::Index row = 0; row < profile.velocity_limits.rows(); ++row)
  {
    msg.velocity_limits_lower.push_back(profile.velocity_limits(row, 0));
    msg.velocity_limits_upper.push_back(profile.velocity_limits(row, 1));
  }
  for (Eigen::Index row = 0; row < profile.acceleration_limits.rows(); ++row)
  {
    msg.acceleration_limits_lower.push_back(profile.acceleration_limits(row, 0));
    msg.acceleration_limits_upper.push_back(profile.acceleration_limits(row, 1));
  }
  msg.max_velocity_scaling_factor = { profile.max_velocity_scaling_factor };
  msg.max_acceleration_scaling_factor = { profile.max_acceleration_scaling_factor };
  msg.minimum_time_delta = { profile.minimum_time_delta };
  return msg;
}

namespace
{
Eigen::MatrixX2d limitsFromMsg(const std::vector<double>& lower, const std::vector<double>& upper, const std::string& name)
{
  if (lower.size() != upper.size())
    throw std::invalid_argument(name + "_lower and " + name + "_upper must have the same length");
  Eigen::MatrixX2d limits(static_cast<Eigen::Index>(lower.size()), 2);
  for (std::size_t i = 0; i < lower.size(); ++i)
  {
    requireFinite(lower[i], name + "_lower");
    requireFinite(upper[i], name + "_upper");
    if (lower[i] > upper[i])
      throw std::invalid_argument(name + ": a lower limit is above its upper limit");
    limits(static_cast<Eigen::Index>(i), 0) = lower[i];
    limits(static_cast<Eigen::Index>(i), 1) = upper[i];
  }
  return limits;
}
}  // namespace

std::shared_ptr<tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile>
fromMsg(const profile_msgs::IterativeSplineParameterizationCompositeProfile& msg)
{
  auto profile = std::make_shared<tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile>();
  assignIfPresent(profile->add_points, msg.add_points, "add_points");
  assignIfPresent(profile->override_limits, msg.override_limits, "override_limits");
  // A limit list left out (both bounds empty) keeps the profile's limits.
  if (!msg.velocity_limits_lower.empty() || !msg.velocity_limits_upper.empty())
    profile->velocity_limits = limitsFromMsg(msg.velocity_limits_lower, msg.velocity_limits_upper, "velocity_limits");
  if (!msg.acceleration_limits_lower.empty() || !msg.acceleration_limits_upper.empty())
    profile->acceleration_limits =
        limitsFromMsg(msg.acceleration_limits_lower, msg.acceleration_limits_upper, "acceleration_limits");
  applyValue(profile->max_velocity_scaling_factor, msg.max_velocity_scaling_factor, "max_velocity_scaling_factor",
             [](double v, const std::string& n) { requireScalingFactor(v, n); });
  applyValue(profile->max_acceleration_scaling_factor, msg.max_acceleration_scaling_factor,
             "max_acceleration_scaling_factor", [](double v, const std::string& n) { requireScalingFactor(v, n); });
  applyValue(profile->minimum_time_delta, msg.minimum_time_delta, "minimum_time_delta",
             [](double v, const std::string& n) { requireNonNegative(v, n); });
  return profile;
}

profile_msgs::IterativeSplineParameterizationMoveProfile
toMsg(const tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile& profile)
{
  profile_msgs::IterativeSplineParameterizationMoveProfile msg;
  msg.max_velocity_scaling_factor = { profile.max_velocity_scaling_factor };
  msg.max_acceleration_scaling_factor = { profile.max_acceleration_scaling_factor };
  return msg;
}

std::shared_ptr<tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile>
fromMsg(const profile_msgs::IterativeSplineParameterizationMoveProfile& msg)
{
  auto profile = std::make_shared<tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile>();
  applyValue(profile->max_velocity_scaling_factor, msg.max_velocity_scaling_factor, "max_velocity_scaling_factor",
             [](double v, const std::string& n) { requireScalingFactor(v, n); });
  applyValue(profile->max_acceleration_scaling_factor, msg.max_acceleration_scaling_factor,
             "max_acceleration_scaling_factor", [](double v, const std::string& n) { requireScalingFactor(v, n); });
  return profile;
}
}  // namespace tesseract_planning_conversions
