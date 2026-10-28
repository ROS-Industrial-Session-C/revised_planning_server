#include <tesseract_planning_conversions/profile_conversions.hpp>

#include <tesseract_rosutils/conversions.h>

#include "optional_fields.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace tesseract_planning_conversions
{
namespace
{
namespace profile_msgs = tesseract_planning_profile_msgs::msg;

std::pair<std::string, std::string> normalizePair(const std::string& first,
                                                  const std::string& second,
                                                  const std::string& field)
{
  if (first.empty() || second.empty())
    throw std::invalid_argument(field + " link names must not be empty");
  if (first == second)
    throw std::invalid_argument(field + " must contain two different link names");

  // Tesseract collision-pair keys are unordered. Canonical ordering also lets
  // the message converter detect reversed duplicates such as (A, B) and (B, A).
  return (first < second) ? std::make_pair(first, second) : std::make_pair(second, first);
}

std::vector<double> toStdVector(const Eigen::VectorXd& values)
{
  std::vector<double> output(static_cast<std::size_t>(values.size()));
  if (!output.empty())
    std::copy_n(values.data(), values.size(), output.begin());
  return output;
}

std::size_t getProfileRank(const tesseract::common::Profile& profile)
{
  // Use an explicit stable rank rather than typeid().hash_code(), whose value is
  // not guaranteed to be reproducible between processes or platforms. Append new types;
  // do not renumber existing ones.
  namespace planners = tesseract::motion_planners;
  const auto* p = &profile;
  if (dynamic_cast<const planners::TrajOptDefaultMoveProfile*>(p) != nullptr)
    return 0;
  if (dynamic_cast<const planners::TrajOptDefaultCompositeProfile*>(p) != nullptr)
    return 1;
  if (dynamic_cast<const planners::OMPLRealVectorMoveProfile*>(p) != nullptr)
    return 2;
  if (dynamic_cast<const tesseract::task_composer::MinLengthProfile*>(p) != nullptr)
    return 3;
  if (dynamic_cast<const planners::TrajOptOSQPSolverProfile*>(p) != nullptr)
    return 4;
  if (dynamic_cast<const planners::TrajOptIfoptDefaultMoveProfile*>(p) != nullptr)
    return 5;
  if (dynamic_cast<const planners::TrajOptIfoptDefaultCompositeProfile*>(p) != nullptr)
    return 6;
  if (dynamic_cast<const planners::TrajOptIfoptOSQPSolverProfile*>(p) != nullptr)
    return 7;
  if (dynamic_cast<const tesseract::task_composer::ContactCheckProfile*>(p) != nullptr)
    return 8;
  if (dynamic_cast<const tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile*>(p) !=
      nullptr)
    return 9;
  if (dynamic_cast<const tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile*>(p) != nullptr)
    return 10;
  if (dynamic_cast<const planners::DescartesDefaultMoveProfile<float>*>(p) != nullptr)
    return 11;
  if (dynamic_cast<const planners::DescartesDefaultMoveProfile<double>*>(p) != nullptr)
    return 12;
  if (dynamic_cast<const planners::DescartesLadderGraphSolverProfile<float>*>(p) != nullptr)
    return 13;
  if (dynamic_cast<const planners::DescartesLadderGraphSolverProfile<double>*>(p) != nullptr)
    return 14;
  if (dynamic_cast<const planners::SimplePlannerFixedSizeMoveProfile*>(p) != nullptr)
    return 15;
  if (dynamic_cast<const planners::SimplePlannerFixedSizeAssignMoveProfile*>(p) != nullptr)
    return 16;
  if (dynamic_cast<const planners::SimplePlannerFixedSizeAssignNoIKMoveProfile*>(p) != nullptr)
    return 17;
  if (dynamic_cast<const planners::SimplePlannerLVSMoveProfile*>(p) != nullptr)
    return 18;
  if (dynamic_cast<const planners::SimplePlannerLVSAssignMoveProfile*>(p) != nullptr)
    return 19;
  if (dynamic_cast<const planners::SimplePlannerLVSAssignNoIKMoveProfile*>(p) != nullptr)
    return 20;
  if (dynamic_cast<const planners::SimplePlannerLVSNoIKMoveProfile*>(p) != nullptr)
    return 21;

  throw std::invalid_argument("Unsupported profile type in ProfileDictionary");
}

std::array<double, 6> toCartesianArray(const Eigen::VectorXd& values, const std::string& field)
{
  if (values.size() != 1 && values.size() != 6)
    throw std::invalid_argument(field + " must contain one or six values");

  std::array<double, 6> output{};
  if (values.size() == 1)
  {
    // Tesseract accepts a scalar shorthand; the fixed-size ROS field stores its
    // equivalent expanded value for all six Cartesian dimensions.
    output.fill(values[0]);
  }
  else
  {
    std::copy_n(values.data(), output.size(), output.begin());
  }
  return output;
}

Eigen::VectorXd toCartesianVector(const std::array<double, 6>& values)
{
  Eigen::VectorXd output(6);
  std::copy(values.begin(), values.end(), output.data());
  return output;
}

std::uint8_t toPairMarginOverride(tesseract::collision::CollisionMarginPairOverrideType value)
{
  switch (value)
  {
    case tesseract::collision::CollisionMarginPairOverrideType::NONE:
      return profile_msgs::ContactManagerConfig::PAIR_MARGIN_NONE;
    case tesseract::collision::CollisionMarginPairOverrideType::REPLACE:
      return profile_msgs::ContactManagerConfig::PAIR_MARGIN_REPLACE;
    case tesseract::collision::CollisionMarginPairOverrideType::MODIFY:
      return profile_msgs::ContactManagerConfig::PAIR_MARGIN_MODIFY;
  }
  throw std::invalid_argument("Unsupported CollisionMarginPairOverrideType");
}

tesseract::collision::CollisionMarginPairOverrideType fromPairMarginOverride(std::uint8_t value)
{
  switch (value)
  {
    case profile_msgs::ContactManagerConfig::PAIR_MARGIN_NONE:
      return tesseract::collision::CollisionMarginPairOverrideType::NONE;
    case profile_msgs::ContactManagerConfig::PAIR_MARGIN_REPLACE:
      return tesseract::collision::CollisionMarginPairOverrideType::REPLACE;
    case profile_msgs::ContactManagerConfig::PAIR_MARGIN_MODIFY:
      return tesseract::collision::CollisionMarginPairOverrideType::MODIFY;
    default:
      throw std::invalid_argument("Unknown pair_margin_override_type: " + std::to_string(value));
  }
}

std::uint8_t toAcmOverride(tesseract::collision::ACMOverrideType value)
{
  switch (value)
  {
    case tesseract::collision::ACMOverrideType::NONE:
      return profile_msgs::ContactManagerConfig::ACM_NONE;
    case tesseract::collision::ACMOverrideType::ASSIGN:
      return profile_msgs::ContactManagerConfig::ACM_ASSIGN;
    case tesseract::collision::ACMOverrideType::AND:
      return profile_msgs::ContactManagerConfig::ACM_AND;
    case tesseract::collision::ACMOverrideType::OR:
      return profile_msgs::ContactManagerConfig::ACM_OR;
  }
  throw std::invalid_argument("Unsupported ACMOverrideType");
}

tesseract::collision::ACMOverrideType fromAcmOverride(std::uint8_t value)
{
  switch (value)
  {
    case profile_msgs::ContactManagerConfig::ACM_NONE:
      return tesseract::collision::ACMOverrideType::NONE;
    case profile_msgs::ContactManagerConfig::ACM_ASSIGN:
      return tesseract::collision::ACMOverrideType::ASSIGN;
    case profile_msgs::ContactManagerConfig::ACM_AND:
      return tesseract::collision::ACMOverrideType::AND;
    case profile_msgs::ContactManagerConfig::ACM_OR:
      return tesseract::collision::ACMOverrideType::OR;
    default:
      throw std::invalid_argument("Unknown acm_override_type: " + std::to_string(value));
  }
}

std::uint8_t toContactTestType(tesseract::collision::ContactTestType value)
{
  switch (value)
  {
    case tesseract::collision::ContactTestType::FIRST:
      return profile_msgs::ContactRequest::TEST_FIRST;
    case tesseract::collision::ContactTestType::CLOSEST:
      return profile_msgs::ContactRequest::TEST_CLOSEST;
    case tesseract::collision::ContactTestType::ALL:
      return profile_msgs::ContactRequest::TEST_ALL;
    case tesseract::collision::ContactTestType::LIMITED:
      return profile_msgs::ContactRequest::TEST_LIMITED;
  }
  throw std::invalid_argument("Unsupported ContactTestType");
}

tesseract::collision::ContactTestType fromContactTestType(std::uint8_t value)
{
  switch (value)
  {
    case profile_msgs::ContactRequest::TEST_FIRST:
      return tesseract::collision::ContactTestType::FIRST;
    case profile_msgs::ContactRequest::TEST_CLOSEST:
      return tesseract::collision::ContactTestType::CLOSEST;
    case profile_msgs::ContactRequest::TEST_ALL:
      return tesseract::collision::ContactTestType::ALL;
    case profile_msgs::ContactRequest::TEST_LIMITED:
      return tesseract::collision::ContactTestType::LIMITED;
    default:
      throw std::invalid_argument("Unknown contact test_type: " + std::to_string(value));
  }
}

std::uint8_t toEvaluatorType(tesseract::collision::CollisionEvaluatorType value)
{
  switch (value)
  {
    case tesseract::collision::CollisionEvaluatorType::NONE:
      return profile_msgs::CollisionCheckConfig::EVALUATOR_NONE;
    case tesseract::collision::CollisionEvaluatorType::DISCRETE:
      return profile_msgs::CollisionCheckConfig::EVALUATOR_DISCRETE;
    case tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE:
      return profile_msgs::CollisionCheckConfig::EVALUATOR_LVS_DISCRETE;
    case tesseract::collision::CollisionEvaluatorType::CONTINUOUS:
      return profile_msgs::CollisionCheckConfig::EVALUATOR_CONTINUOUS;
    case tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS:
      return profile_msgs::CollisionCheckConfig::EVALUATOR_LVS_CONTINUOUS;
  }
  throw std::invalid_argument("Unsupported CollisionEvaluatorType");
}

tesseract::collision::CollisionEvaluatorType fromEvaluatorType(std::uint8_t value)
{
  switch (value)
  {
    case profile_msgs::CollisionCheckConfig::EVALUATOR_NONE:
      return tesseract::collision::CollisionEvaluatorType::NONE;
    case profile_msgs::CollisionCheckConfig::EVALUATOR_DISCRETE:
      return tesseract::collision::CollisionEvaluatorType::DISCRETE;
    case profile_msgs::CollisionCheckConfig::EVALUATOR_LVS_DISCRETE:
      return tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;
    case profile_msgs::CollisionCheckConfig::EVALUATOR_CONTINUOUS:
      return tesseract::collision::CollisionEvaluatorType::CONTINUOUS;
    case profile_msgs::CollisionCheckConfig::EVALUATOR_LVS_CONTINUOUS:
      return tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
    default:
      throw std::invalid_argument("Unknown evaluator_type: " + std::to_string(value));
  }
}

std::uint8_t toProgramType(tesseract::collision::CollisionCheckProgramType value)
{
  switch (value)
  {
    case tesseract::collision::CollisionCheckProgramType::ALL:
      return profile_msgs::CollisionCheckConfig::PROGRAM_ALL;
    case tesseract::collision::CollisionCheckProgramType::ALL_EXCEPT_START:
      return profile_msgs::CollisionCheckConfig::PROGRAM_ALL_EXCEPT_START;
    case tesseract::collision::CollisionCheckProgramType::ALL_EXCEPT_END:
      return profile_msgs::CollisionCheckConfig::PROGRAM_ALL_EXCEPT_END;
    case tesseract::collision::CollisionCheckProgramType::START_ONLY:
      return profile_msgs::CollisionCheckConfig::PROGRAM_START_ONLY;
    case tesseract::collision::CollisionCheckProgramType::END_ONLY:
      return profile_msgs::CollisionCheckConfig::PROGRAM_END_ONLY;
    case tesseract::collision::CollisionCheckProgramType::INTERMEDIATE_ONLY:
      return profile_msgs::CollisionCheckConfig::PROGRAM_INTERMEDIATE_ONLY;
  }
  throw std::invalid_argument("Unsupported CollisionCheckProgramType");
}

tesseract::collision::CollisionCheckProgramType fromProgramType(std::uint8_t value)
{
  switch (value)
  {
    case profile_msgs::CollisionCheckConfig::PROGRAM_ALL:
      return tesseract::collision::CollisionCheckProgramType::ALL;
    case profile_msgs::CollisionCheckConfig::PROGRAM_ALL_EXCEPT_START:
      return tesseract::collision::CollisionCheckProgramType::ALL_EXCEPT_START;
    case profile_msgs::CollisionCheckConfig::PROGRAM_ALL_EXCEPT_END:
      return tesseract::collision::CollisionCheckProgramType::ALL_EXCEPT_END;
    case profile_msgs::CollisionCheckConfig::PROGRAM_START_ONLY:
      return tesseract::collision::CollisionCheckProgramType::START_ONLY;
    case profile_msgs::CollisionCheckConfig::PROGRAM_END_ONLY:
      return tesseract::collision::CollisionCheckProgramType::END_ONLY;
    case profile_msgs::CollisionCheckConfig::PROGRAM_INTERMEDIATE_ONLY:
      return tesseract::collision::CollisionCheckProgramType::INTERMEDIATE_ONLY;
    default:
      throw std::invalid_argument("Unknown check_program_mode: " + std::to_string(value));
  }
}

std::uint8_t toExitType(tesseract::collision::CollisionCheckExitType value)
{
  switch (value)
  {
    case tesseract::collision::CollisionCheckExitType::FIRST:
      return profile_msgs::CollisionCheckConfig::EXIT_FIRST;
    case tesseract::collision::CollisionCheckExitType::ONE_PER_STEP:
      return profile_msgs::CollisionCheckConfig::EXIT_ONE_PER_STEP;
    case tesseract::collision::CollisionCheckExitType::ALL:
      return profile_msgs::CollisionCheckConfig::EXIT_ALL;
  }
  throw std::invalid_argument("Unsupported CollisionCheckExitType");
}

tesseract::collision::CollisionCheckExitType fromExitType(std::uint8_t value)
{
  switch (value)
  {
    case profile_msgs::CollisionCheckConfig::EXIT_FIRST:
      return tesseract::collision::CollisionCheckExitType::FIRST;
    case profile_msgs::CollisionCheckConfig::EXIT_ONE_PER_STEP:
      return tesseract::collision::CollisionCheckExitType::ONE_PER_STEP;
    case profile_msgs::CollisionCheckConfig::EXIT_ALL:
      return tesseract::collision::CollisionCheckExitType::ALL;
    default:
      throw std::invalid_argument("Unknown exit_condition: " + std::to_string(value));
  }
}
}  // namespace

namespace
{
using detail::assignIfPresent;
using detail::hasArray;
using detail::optionalElement;
using detail::optionalMessage;

std::vector<double> cartesianToVector(const Eigen::VectorXd& values, const std::string& field)
{
  const auto array = toCartesianArray(values, field);
  return std::vector<double>(array.begin(), array.end());
}

/// Cartesian tolerances and weights: left out keeps `target`; one value stands for all six.
void applyCartesianArray(Eigen::VectorXd& target, const std::vector<double>& field, const std::string& name)
{
  if (!hasArray(field, 6, name, true))
    return;
  std::array<double, 6> values{};
  if (field.size() == 1)
    values.fill(field.front());
  else
    std::copy_n(field.begin(), values.size(), values.begin());
  target = toCartesianVector(values);
}

void applyEigen(Eigen::VectorXd& target, const std::vector<double>& field)
{
  if (!field.empty())
    target = tesseract_rosutils::toEigen(field);
}
}  // namespace

profile_msgs::TrajOptCartesianWaypointConfig
toMsg(const tesseract::motion_planners::TrajOptCartesianWaypointConfig& config)
{
  profile_msgs::TrajOptCartesianWaypointConfig msg;
  msg.enabled = { config.enabled };
  msg.use_tolerance_override = { config.use_tolerance_override };
  msg.lower_tolerance = cartesianToVector(config.lower_tolerance, "cartesian lower_tolerance");
  msg.upper_tolerance = cartesianToVector(config.upper_tolerance, "cartesian upper_tolerance");
  msg.coeff = cartesianToVector(config.coeff, "cartesian coeff");
  return msg;
}

void applyMsg(tesseract::motion_planners::TrajOptCartesianWaypointConfig& config,
              const profile_msgs::TrajOptCartesianWaypointConfig& msg)
{
  assignIfPresent(config.enabled, msg.enabled, "enabled");
  assignIfPresent(config.use_tolerance_override, msg.use_tolerance_override, "use_tolerance_override");
  applyCartesianArray(config.lower_tolerance, msg.lower_tolerance, "lower_tolerance");
  applyCartesianArray(config.upper_tolerance, msg.upper_tolerance, "upper_tolerance");
  applyCartesianArray(config.coeff, msg.coeff, "coeff");
}

tesseract::motion_planners::TrajOptCartesianWaypointConfig
fromMsg(const profile_msgs::TrajOptCartesianWaypointConfig& msg)
{
  tesseract::motion_planners::TrajOptCartesianWaypointConfig config;
  applyMsg(config, msg);
  return config;
}

profile_msgs::TrajOptJointWaypointConfig
toMsg(const tesseract::motion_planners::TrajOptJointWaypointConfig& config)
{
  profile_msgs::TrajOptJointWaypointConfig msg;
  msg.enabled = { config.enabled };
  msg.use_tolerance_override = { config.use_tolerance_override };
  msg.lower_tolerance = toStdVector(config.lower_tolerance);
  msg.upper_tolerance = toStdVector(config.upper_tolerance);
  msg.coeff = toStdVector(config.coeff);
  return msg;
}

void applyMsg(tesseract::motion_planners::TrajOptJointWaypointConfig& config,
              const profile_msgs::TrajOptJointWaypointConfig& msg)
{
  assignIfPresent(config.enabled, msg.enabled, "enabled");
  assignIfPresent(config.use_tolerance_override, msg.use_tolerance_override, "use_tolerance_override");
  applyEigen(config.lower_tolerance, msg.lower_tolerance);
  applyEigen(config.upper_tolerance, msg.upper_tolerance);
  applyEigen(config.coeff, msg.coeff);
}

tesseract::motion_planners::TrajOptJointWaypointConfig
fromMsg(const profile_msgs::TrajOptJointWaypointConfig& msg)
{
  tesseract::motion_planners::TrajOptJointWaypointConfig config;
  applyMsg(config, msg);
  return config;
}

profile_msgs::CollisionCoeffData toMsg(const trajopt_common::CollisionCoeffData& config)
{
  profile_msgs::CollisionCoeffData msg;
  msg.default_coefficient = { config.getDefaultCollisionCoeff() };

  for (const auto& [pair, coefficient] : config.getCollisionCoeffPairData())
  {
    profile_msgs::CollisionCoefficientPair pair_msg;
    pair_msg.first_link = pair.first;
    pair_msg.second_link = pair.second;
    pair_msg.coefficient = coefficient;
    msg.pair_coefficients.push_back(std::move(pair_msg));
  }

  std::sort(msg.pair_coefficients.begin(),
            msg.pair_coefficients.end(),
            [](const auto& lhs, const auto& rhs) {
              return std::tie(lhs.first_link, lhs.second_link) < std::tie(rhs.first_link, rhs.second_link);
            });
  return msg;
}

void applyMsg(trajopt_common::CollisionCoeffData& config, const profile_msgs::CollisionCoeffData& msg)
{
  if (const auto default_coefficient = optionalElement(msg.default_coefficient, "default_coefficient"))
    config.setDefaultCollisionCoeff(*default_coefficient);

  std::set<std::pair<std::string, std::string>> seen;
  for (const auto& pair_msg : msg.pair_coefficients)
  {
    const auto pair = normalizePair(pair_msg.first_link, pair_msg.second_link, "collision coefficient pair");
    if (!seen.insert(pair).second)
      throw std::invalid_argument("Duplicate collision coefficient pair: " + pair.first + ", " + pair.second);
    config.setCollisionCoeff(pair.first, pair.second, pair_msg.coefficient);
  }
}

trajopt_common::CollisionCoeffData fromMsg(const profile_msgs::CollisionCoeffData& msg)
{
  trajopt_common::CollisionCoeffData config;
  applyMsg(config, msg);
  return config;
}

profile_msgs::ContactManagerConfig toMsg(const tesseract::collision::ContactManagerConfig& config)
{
  config.validate();
  profile_msgs::ContactManagerConfig msg;

  // The bounded sequence preserves optional semantics: [] means no override,
  // whereas [0.0] explicitly overrides the default margin with zero.
  if (config.default_margin.has_value())
  {
    msg.default_margin.push_back(config.default_margin.value());
  }

  msg.pair_margin_override_type = { toPairMarginOverride(config.pair_margin_override_type) };
  for (const auto& [pair, margin] : config.pair_margin_data.getCollisionMargins())
  {
    profile_msgs::CollisionMarginPair pair_msg;
    pair_msg.first_link = pair.first;
    pair_msg.second_link = pair.second;
    pair_msg.margin = margin;
    msg.pair_margins.push_back(std::move(pair_msg));
  }
  std::sort(msg.pair_margins.begin(), msg.pair_margins.end(), [](const auto& lhs, const auto& rhs) {
    return std::tie(lhs.first_link, lhs.second_link) < std::tie(rhs.first_link, rhs.second_link);
  });

  msg.acm_override_type = { toAcmOverride(config.acm_override_type) };
  for (const auto& [pair, reason] : config.acm.getAllAllowedCollisions())
  {
    profile_msgs::AllowedCollisionEntry entry;
    entry.first_link = pair.first;
    entry.second_link = pair.second;
    entry.reason = reason;
    msg.allowed_collisions.push_back(std::move(entry));
  }
  std::sort(msg.allowed_collisions.begin(), msg.allowed_collisions.end(), [](const auto& lhs, const auto& rhs) {
    return std::tie(lhs.first_link, lhs.second_link) < std::tie(rhs.first_link, rhs.second_link);
  });

  for (const auto& [object_name, enabled] : config.modify_object_enabled)
  {
    profile_msgs::ObjectEnabledEntry entry;
    entry.object_name = object_name;
    entry.enabled = enabled;
    msg.object_enabled.push_back(std::move(entry));
  }
  std::sort(msg.object_enabled.begin(), msg.object_enabled.end(), [](const auto& lhs, const auto& rhs) {
    return lhs.object_name < rhs.object_name;
  });
  return msg;
}

void applyMsg(tesseract::collision::ContactManagerConfig& config, const profile_msgs::ContactManagerConfig& msg)
{
  if (const auto default_margin = optionalElement(msg.default_margin, "default_margin"))
    config.default_margin = *default_margin;

  if (const auto type = optionalElement(msg.pair_margin_override_type, "pair_margin_override_type"))
    config.pair_margin_override_type = fromPairMarginOverride(*type);
  std::set<std::pair<std::string, std::string>> seen_margins;
  for (const auto& pair_msg : msg.pair_margins)
  {
    const auto pair = normalizePair(pair_msg.first_link, pair_msg.second_link, "collision margin pair");
    if (!seen_margins.insert(pair).second)
      throw std::invalid_argument("Duplicate collision margin pair: " + pair.first + ", " + pair.second);
    config.pair_margin_data.setCollisionMargin(pair.first, pair.second, pair_msg.margin);
  }

  if (const auto type = optionalElement(msg.acm_override_type, "acm_override_type"))
    config.acm_override_type = fromAcmOverride(*type);
  std::set<std::pair<std::string, std::string>> seen_allowed;
  for (const auto& entry : msg.allowed_collisions)
  {
    const auto pair = normalizePair(entry.first_link, entry.second_link, "allowed collision pair");
    if (!seen_allowed.insert(pair).second)
      throw std::invalid_argument("Duplicate allowed collision pair: " + pair.first + ", " + pair.second);
    config.acm.addAllowedCollision(pair.first, pair.second, entry.reason);
  }

  for (const auto& entry : msg.object_enabled)
  {
    if (entry.object_name.empty())
      throw std::invalid_argument("Collision object name must not be empty");
    if (!config.modify_object_enabled.emplace(entry.object_name, entry.enabled).second)
      throw std::invalid_argument("Duplicate collision object entry: " + entry.object_name);
  }

  config.validate();
}

tesseract::collision::ContactManagerConfig fromMsg(const profile_msgs::ContactManagerConfig& msg)
{
  tesseract::collision::ContactManagerConfig config;
  applyMsg(config, msg);
  return config;
}

profile_msgs::ContactRequest toMsg(const tesseract::collision::ContactRequest& request)
{
  // Function objects are process-local executable state and have no portable
  // ROS message representation; validators must remain server-side.
  if (request.is_valid != nullptr)
    throw std::invalid_argument("ContactResultValidator callbacks cannot be represented in ROS messages");
  if (request.contact_limit < 0)
    throw std::invalid_argument("contact_limit must not be negative");
  if (request.type == tesseract::collision::ContactTestType::LIMITED && request.contact_limit <= 0)
    throw std::invalid_argument("contact_limit must be positive for ContactTestType::LIMITED");

  profile_msgs::ContactRequest msg;
  msg.test_type = { toContactTestType(request.type) };
  msg.calculate_penetration = { request.calculate_penetration };
  msg.calculate_distance = { request.calculate_distance };
  msg.contact_limit = { request.contact_limit };
  return msg;
}

void applyMsg(tesseract::collision::ContactRequest& request, const profile_msgs::ContactRequest& msg)
{
  if (const auto test_type = optionalElement(msg.test_type, "test_type"))
    request.type = fromContactTestType(*test_type);
  assignIfPresent(request.calculate_penetration, msg.calculate_penetration, "calculate_penetration");
  assignIfPresent(request.calculate_distance, msg.calculate_distance, "calculate_distance");
  if (const auto contact_limit = optionalElement(msg.contact_limit, "contact_limit"))
  {
    if (*contact_limit < 0)
      throw std::invalid_argument("contact_limit must not be negative");
    request.contact_limit = static_cast<long>(*contact_limit);
  }
  if (request.type == tesseract::collision::ContactTestType::LIMITED && request.contact_limit <= 0)
    throw std::invalid_argument("contact_limit must be positive for TEST_LIMITED");
}

tesseract::collision::ContactRequest fromMsg(const profile_msgs::ContactRequest& msg)
{
  tesseract::collision::ContactRequest request;
  applyMsg(request, msg);
  return request;
}

profile_msgs::CollisionCheckConfig toMsg(const tesseract::collision::CollisionCheckConfig& config)
{
  if (config.longest_valid_segment_length <= 0)
    throw std::invalid_argument("longest_valid_segment_length must be positive");

  profile_msgs::CollisionCheckConfig msg;
  msg.contact_request = { toMsg(config.contact_request) };
  msg.evaluator_type = { toEvaluatorType(config.type) };
  msg.longest_valid_segment_length = { config.longest_valid_segment_length };
  msg.check_program_mode = { toProgramType(config.check_program_mode) };
  msg.exit_condition = { toExitType(config.exit_condition) };
  return msg;
}

void applyMsg(tesseract::collision::CollisionCheckConfig& config, const profile_msgs::CollisionCheckConfig& msg)
{
  if (const auto* contact_request = optionalMessage(msg.contact_request, "contact_request"))
    applyMsg(config.contact_request, *contact_request);
  if (const auto type = optionalElement(msg.evaluator_type, "evaluator_type"))
    config.type = fromEvaluatorType(*type);
  if (const auto length = optionalElement(msg.longest_valid_segment_length, "longest_valid_segment_length"))
  {
    if (*length <= 0)
      throw std::invalid_argument("longest_valid_segment_length must be positive");
    config.longest_valid_segment_length = *length;
  }
  if (const auto mode = optionalElement(msg.check_program_mode, "check_program_mode"))
    config.check_program_mode = fromProgramType(*mode);
  if (const auto exit = optionalElement(msg.exit_condition, "exit_condition"))
    config.exit_condition = fromExitType(*exit);
}

tesseract::collision::CollisionCheckConfig fromMsg(const profile_msgs::CollisionCheckConfig& msg)
{
  tesseract::collision::CollisionCheckConfig config;
  applyMsg(config, msg);
  return config;
}

profile_msgs::TrajOptCollisionConfig toMsg(const trajopt_common::TrajOptCollisionConfig& config)
{
  if (config.collision_margin_buffer < 0)
    throw std::invalid_argument("collision_margin_buffer must not be negative");
  if (config.max_num_cnt <= 0)
    throw std::invalid_argument("max_num_cnt must be positive");

  profile_msgs::TrajOptCollisionConfig msg;
  msg.enabled = { config.enabled };
  msg.contact_manager_config = { toMsg(config.contact_manager_config) };
  msg.collision_check_config = { toMsg(config.collision_check_config) };
  msg.collision_coeff_data = { toMsg(config.collision_coeff_data) };
  msg.collision_margin_buffer = { config.collision_margin_buffer };
  msg.max_num_cnt = { config.max_num_cnt };
  return msg;
}

void applyMsg(trajopt_common::TrajOptCollisionConfig& config, const profile_msgs::TrajOptCollisionConfig& msg)
{
  assignIfPresent(config.enabled, msg.enabled, "enabled");
  if (const auto* contact_manager_config = optionalMessage(msg.contact_manager_config, "contact_manager_config"))
    applyMsg(config.contact_manager_config, *contact_manager_config);
  if (const auto* collision_check_config = optionalMessage(msg.collision_check_config, "collision_check_config"))
    applyMsg(config.collision_check_config, *collision_check_config);
  if (const auto* collision_coeff_data = optionalMessage(msg.collision_coeff_data, "collision_coeff_data"))
    applyMsg(config.collision_coeff_data, *collision_coeff_data);
  if (const auto buffer = optionalElement(msg.collision_margin_buffer, "collision_margin_buffer"))
  {
    if (*buffer < 0)
      throw std::invalid_argument("collision_margin_buffer must not be negative");
    config.collision_margin_buffer = *buffer;
  }
  if (const auto max_num_cnt = optionalElement(msg.max_num_cnt, "max_num_cnt"))
  {
    if (*max_num_cnt <= 0)
      throw std::invalid_argument("max_num_cnt must be positive");
    config.max_num_cnt = *max_num_cnt;
  }
}

trajopt_common::TrajOptCollisionConfig fromMsg(const profile_msgs::TrajOptCollisionConfig& msg)
{
  trajopt_common::TrajOptCollisionConfig config;
  applyMsg(config, msg);
  return config;
}

profile_msgs::TrajOptDefaultMoveProfile
toMsg(const tesseract::motion_planners::TrajOptDefaultMoveProfile& profile)
{
  profile_msgs::TrajOptDefaultMoveProfile msg;
  msg.cartesian_cost_config = { toMsg(profile.cartesian_cost_config) };
  msg.cartesian_constraint_config = { toMsg(profile.cartesian_constraint_config) };
  msg.joint_cost_config = { toMsg(profile.joint_cost_config) };
  msg.joint_constraint_config = { toMsg(profile.joint_constraint_config) };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::TrajOptDefaultMoveProfile>
fromMsg(const profile_msgs::TrajOptDefaultMoveProfile& msg)
{
  // The default-constructed profile has the cost configs disabled; a config the message omits keeps that.
  // A config the message does carry replaces the profile's copy and starts from the plain config defaults,
  // so sending a cost config turns that cost on.
  auto profile = std::make_shared<tesseract::motion_planners::TrajOptDefaultMoveProfile>();
  if (const auto* config = optionalMessage(msg.cartesian_cost_config, "cartesian_cost_config"))
    profile->cartesian_cost_config = fromMsg(*config);
  if (const auto* config = optionalMessage(msg.cartesian_constraint_config, "cartesian_constraint_config"))
    profile->cartesian_constraint_config = fromMsg(*config);
  if (const auto* config = optionalMessage(msg.joint_cost_config, "joint_cost_config"))
    profile->joint_cost_config = fromMsg(*config);
  if (const auto* config = optionalMessage(msg.joint_constraint_config, "joint_constraint_config"))
    profile->joint_constraint_config = fromMsg(*config);
  return profile;
}

profile_msgs::TrajOptDefaultCompositeProfile
toMsg(const tesseract::motion_planners::TrajOptDefaultCompositeProfile& profile)
{
  profile_msgs::TrajOptDefaultCompositeProfile msg;
  msg.collision_cost_config = { toMsg(profile.collision_cost_config) };
  msg.collision_constraint_config = { toMsg(profile.collision_constraint_config) };
  msg.smooth_velocities = { profile.smooth_velocities };
  msg.velocity_coeff = toStdVector(profile.velocity_coeff);
  msg.smooth_accelerations = { profile.smooth_accelerations };
  msg.acceleration_coeff = toStdVector(profile.acceleration_coeff);
  msg.smooth_jerks = { profile.smooth_jerks };
  msg.jerk_coeff = toStdVector(profile.jerk_coeff);
  msg.avoid_singularity = { profile.avoid_singularity };
  msg.avoid_singularity_coeff = { profile.avoid_singularity_coeff };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::TrajOptDefaultCompositeProfile>
fromMsg(const profile_msgs::TrajOptDefaultCompositeProfile& msg)
{
  // Fields the message leaves out keep the default-constructed profile's values.
  auto profile = std::make_shared<tesseract::motion_planners::TrajOptDefaultCompositeProfile>();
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
  assignIfPresent(profile->avoid_singularity, msg.avoid_singularity, "avoid_singularity");
  assignIfPresent(profile->avoid_singularity_coeff, msg.avoid_singularity_coeff, "avoid_singularity_coeff");
  return profile;
}

profile_msgs::BiTRRTConfigurator toMsg(const tesseract::motion_planners::BiTRRTConfigurator& configurator)
{
  profile_msgs::BiTRRTConfigurator msg;
  msg.range = { configurator.range };
  msg.temp_change_factor = { configurator.temp_change_factor };
  msg.cost_threshold = { configurator.cost_threshold };
  msg.init_temperature = { configurator.init_temperature };
  msg.frontier_threshold = { configurator.frontier_threshold };
  msg.frontier_node_ratio = { configurator.frontier_node_ratio };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::BiTRRTConfigurator>
fromMsg(const profile_msgs::BiTRRTConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::BiTRRTConfigurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->temp_change_factor, msg.temp_change_factor, "temp_change_factor");
  // The Tesseract default is infinity, which a .msg cannot express, so a client that wants "no limit"
  // explicitly sends the largest double. Leaving the field out keeps the default.
  if (const auto cost_threshold = optionalElement(msg.cost_threshold, "cost_threshold"))
  {
    configurator->cost_threshold = *cost_threshold >= std::numeric_limits<double>::max() ?
                                       std::numeric_limits<double>::infinity() :
                                       *cost_threshold;
  }
  assignIfPresent(configurator->init_temperature, msg.init_temperature, "init_temperature");
  assignIfPresent(configurator->frontier_threshold, msg.frontier_threshold, "frontier_threshold");
  assignIfPresent(configurator->frontier_node_ratio, msg.frontier_node_ratio, "frontier_node_ratio");
  return configurator;
}

profile_msgs::BKPIECE1Configurator toMsg(const tesseract::motion_planners::BKPIECE1Configurator& configurator)
{
  profile_msgs::BKPIECE1Configurator msg;
  msg.range = { configurator.range };
  msg.border_fraction = { configurator.border_fraction };
  msg.failed_expansion_score_factor = { configurator.failed_expansion_score_factor };
  msg.min_valid_path_fraction = { configurator.min_valid_path_fraction };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::BKPIECE1Configurator>
fromMsg(const profile_msgs::BKPIECE1Configurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::BKPIECE1Configurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->border_fraction, msg.border_fraction, "border_fraction");
  assignIfPresent(configurator->failed_expansion_score_factor, msg.failed_expansion_score_factor, "failed_expansion_score_factor");
  assignIfPresent(configurator->min_valid_path_fraction, msg.min_valid_path_fraction, "min_valid_path_fraction");
  return configurator;
}

profile_msgs::ESTConfigurator toMsg(const tesseract::motion_planners::ESTConfigurator& configurator)
{
  profile_msgs::ESTConfigurator msg;
  msg.range = { configurator.range };
  msg.goal_bias = { configurator.goal_bias };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::ESTConfigurator>
fromMsg(const profile_msgs::ESTConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::ESTConfigurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->goal_bias, msg.goal_bias, "goal_bias");
  return configurator;
}

profile_msgs::KPIECE1Configurator toMsg(const tesseract::motion_planners::KPIECE1Configurator& configurator)
{
  profile_msgs::KPIECE1Configurator msg;
  msg.range = { configurator.range };
  msg.goal_bias = { configurator.goal_bias };
  msg.border_fraction = { configurator.border_fraction };
  msg.failed_expansion_score_factor = { configurator.failed_expansion_score_factor };
  msg.min_valid_path_fraction = { configurator.min_valid_path_fraction };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::KPIECE1Configurator>
fromMsg(const profile_msgs::KPIECE1Configurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::KPIECE1Configurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->goal_bias, msg.goal_bias, "goal_bias");
  assignIfPresent(configurator->border_fraction, msg.border_fraction, "border_fraction");
  assignIfPresent(configurator->failed_expansion_score_factor, msg.failed_expansion_score_factor, "failed_expansion_score_factor");
  assignIfPresent(configurator->min_valid_path_fraction, msg.min_valid_path_fraction, "min_valid_path_fraction");
  return configurator;
}

profile_msgs::LazyPRMstarConfigurator
toMsg(const tesseract::motion_planners::LazyPRMstarConfigurator& /*configurator*/)
{
  return profile_msgs::LazyPRMstarConfigurator();
}

std::shared_ptr<tesseract::motion_planners::LazyPRMstarConfigurator>
fromMsg(const profile_msgs::LazyPRMstarConfigurator& /*msg*/)
{
  return std::make_shared<tesseract::motion_planners::LazyPRMstarConfigurator>();
}

profile_msgs::LBKPIECE1Configurator toMsg(const tesseract::motion_planners::LBKPIECE1Configurator& configurator)
{
  profile_msgs::LBKPIECE1Configurator msg;
  msg.range = { configurator.range };
  msg.border_fraction = { configurator.border_fraction };
  msg.min_valid_path_fraction = { configurator.min_valid_path_fraction };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::LBKPIECE1Configurator>
fromMsg(const profile_msgs::LBKPIECE1Configurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::LBKPIECE1Configurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->border_fraction, msg.border_fraction, "border_fraction");
  assignIfPresent(configurator->min_valid_path_fraction, msg.min_valid_path_fraction, "min_valid_path_fraction");
  return configurator;
}

profile_msgs::PRMConfigurator toMsg(const tesseract::motion_planners::PRMConfigurator& configurator)
{
  profile_msgs::PRMConfigurator msg;
  msg.max_nearest_neighbors = { configurator.max_nearest_neighbors };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::PRMConfigurator> fromMsg(const profile_msgs::PRMConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::PRMConfigurator>();
  assignIfPresent(configurator->max_nearest_neighbors, msg.max_nearest_neighbors, "max_nearest_neighbors");
  return configurator;
}

profile_msgs::PRMstarConfigurator toMsg(const tesseract::motion_planners::PRMstarConfigurator& /*configurator*/)
{
  return profile_msgs::PRMstarConfigurator();
}

std::shared_ptr<tesseract::motion_planners::PRMstarConfigurator>
fromMsg(const profile_msgs::PRMstarConfigurator& /*msg*/)
{
  return std::make_shared<tesseract::motion_planners::PRMstarConfigurator>();
}

profile_msgs::RRTConfigurator toMsg(const tesseract::motion_planners::RRTConfigurator& configurator)
{
  profile_msgs::RRTConfigurator msg;
  msg.range = { configurator.range };
  msg.goal_bias = { configurator.goal_bias };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::RRTConfigurator> fromMsg(const profile_msgs::RRTConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::RRTConfigurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->goal_bias, msg.goal_bias, "goal_bias");
  return configurator;
}

profile_msgs::RRTConnectConfigurator toMsg(const tesseract::motion_planners::RRTConnectConfigurator& configurator)
{
  profile_msgs::RRTConnectConfigurator msg;
  msg.range = { configurator.range };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::RRTConnectConfigurator>
fromMsg(const profile_msgs::RRTConnectConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::RRTConnectConfigurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  return configurator;
}

profile_msgs::RRTstarConfigurator toMsg(const tesseract::motion_planners::RRTstarConfigurator& configurator)
{
  profile_msgs::RRTstarConfigurator msg;
  msg.range = { configurator.range };
  msg.goal_bias = { configurator.goal_bias };
  msg.delay_collision_checking = { configurator.delay_collision_checking };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::RRTstarConfigurator>
fromMsg(const profile_msgs::RRTstarConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::RRTstarConfigurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->goal_bias, msg.goal_bias, "goal_bias");
  assignIfPresent(configurator->delay_collision_checking, msg.delay_collision_checking, "delay_collision_checking");
  return configurator;
}

profile_msgs::SBLConfigurator toMsg(const tesseract::motion_planners::SBLConfigurator& configurator)
{
  profile_msgs::SBLConfigurator msg;
  msg.range = { configurator.range };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::SBLConfigurator> fromMsg(const profile_msgs::SBLConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::SBLConfigurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  return configurator;
}

profile_msgs::SPARSConfigurator toMsg(const tesseract::motion_planners::SPARSConfigurator& configurator)
{
  profile_msgs::SPARSConfigurator msg;
  msg.max_failures = { configurator.max_failures };
  msg.dense_delta_fraction = { configurator.dense_delta_fraction };
  msg.sparse_delta_fraction = { configurator.sparse_delta_fraction };
  msg.stretch_factor = { configurator.stretch_factor };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::SPARSConfigurator> fromMsg(const profile_msgs::SPARSConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::SPARSConfigurator>();
  assignIfPresent(configurator->max_failures, msg.max_failures, "max_failures");
  assignIfPresent(configurator->dense_delta_fraction, msg.dense_delta_fraction, "dense_delta_fraction");
  assignIfPresent(configurator->sparse_delta_fraction, msg.sparse_delta_fraction, "sparse_delta_fraction");
  assignIfPresent(configurator->stretch_factor, msg.stretch_factor, "stretch_factor");
  return configurator;
}

profile_msgs::TRRTConfigurator toMsg(const tesseract::motion_planners::TRRTConfigurator& configurator)
{
  profile_msgs::TRRTConfigurator msg;
  msg.range = { configurator.range };
  msg.goal_bias = { configurator.goal_bias };
  msg.temp_change_factor = { configurator.temp_change_factor };
  msg.init_temperature = { configurator.init_temperature };
  msg.frontier_threshold = { configurator.frontier_threshold };
  msg.frontier_node_ratio = { configurator.frontier_node_ratio };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::TRRTConfigurator> fromMsg(const profile_msgs::TRRTConfigurator& msg)
{
  auto configurator = std::make_shared<tesseract::motion_planners::TRRTConfigurator>();
  assignIfPresent(configurator->range, msg.range, "range");
  assignIfPresent(configurator->goal_bias, msg.goal_bias, "goal_bias");
  assignIfPresent(configurator->temp_change_factor, msg.temp_change_factor, "temp_change_factor");
  assignIfPresent(configurator->init_temperature, msg.init_temperature, "init_temperature");
  assignIfPresent(configurator->frontier_threshold, msg.frontier_threshold, "frontier_threshold");
  assignIfPresent(configurator->frontier_node_ratio, msg.frontier_node_ratio, "frontier_node_ratio");
  return configurator;
}

profile_msgs::OMPLPlannerConfiguratorPoly
toMsg(const tesseract::motion_planners::OMPLPlannerConfigurator& configurator)
{
  profile_msgs::OMPLPlannerConfiguratorPoly msg;

  if (const auto* c = dynamic_cast<const tesseract::motion_planners::SBLConfigurator*>(&configurator))
  {
    msg.sbl.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::ESTConfigurator*>(&configurator))
  {
    msg.est.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::LBKPIECE1Configurator*>(&configurator))
  {
    msg.lbkpiece1.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::BKPIECE1Configurator*>(&configurator))
  {
    msg.bkpiece1.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::KPIECE1Configurator*>(&configurator))
  {
    msg.kpiece1.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::BiTRRTConfigurator*>(&configurator))
  {
    msg.bitrrt.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::RRTConnectConfigurator*>(&configurator))
  {
    msg.rrt_connect.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::RRTstarConfigurator*>(&configurator))
  {
    msg.rrt_star.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::RRTConfigurator*>(&configurator))
  {
    msg.rrt.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::TRRTConfigurator*>(&configurator))
  {
    msg.trrt.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::PRMConfigurator*>(&configurator))
  {
    msg.prm.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::PRMstarConfigurator*>(&configurator))
  {
    msg.prm_star.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::LazyPRMstarConfigurator*>(&configurator))
  {
    msg.lazy_prm_star.push_back(toMsg(*c));
    return msg;
  }
  if (const auto* c = dynamic_cast<const tesseract::motion_planners::SPARSConfigurator*>(&configurator))
  {
    msg.spars.push_back(toMsg(*c));
    return msg;
  }

  throw std::invalid_argument("Unsupported concrete OMPL planner configurator type");
}

std::shared_ptr<tesseract::motion_planners::OMPLPlannerConfigurator>
fromMsg(const profile_msgs::OMPLPlannerConfiguratorPoly& msg)
{
  const std::size_t alternatives = msg.sbl.size() + msg.est.size() + msg.lbkpiece1.size() + msg.bkpiece1.size() +
                                    msg.kpiece1.size() + msg.bitrrt.size() + msg.rrt.size() + msg.rrt_connect.size() +
                                    msg.rrt_star.size() + msg.trrt.size() + msg.prm.size() + msg.prm_star.size() +
                                    msg.lazy_prm_star.size() + msg.spars.size();
  if (alternatives != 1)
    throw std::invalid_argument("OMPLPlannerConfiguratorPoly must contain exactly one planner alternative");

  if (!msg.sbl.empty())
    return fromMsg(msg.sbl.front());
  if (!msg.est.empty())
    return fromMsg(msg.est.front());
  if (!msg.lbkpiece1.empty())
    return fromMsg(msg.lbkpiece1.front());
  if (!msg.bkpiece1.empty())
    return fromMsg(msg.bkpiece1.front());
  if (!msg.kpiece1.empty())
    return fromMsg(msg.kpiece1.front());
  if (!msg.bitrrt.empty())
    return fromMsg(msg.bitrrt.front());
  if (!msg.rrt.empty())
    return fromMsg(msg.rrt.front());
  if (!msg.rrt_connect.empty())
    return fromMsg(msg.rrt_connect.front());
  if (!msg.rrt_star.empty())
    return fromMsg(msg.rrt_star.front());
  if (!msg.trrt.empty())
    return fromMsg(msg.trrt.front());
  if (!msg.prm.empty())
    return fromMsg(msg.prm.front());
  if (!msg.prm_star.empty())
    return fromMsg(msg.prm_star.front());
  if (!msg.lazy_prm_star.empty())
    return fromMsg(msg.lazy_prm_star.front());
  return fromMsg(msg.spars.front());
}

namespace
{
/// Overwrite only the fields the message carries; the rest of `config` is left as it is.
void applyMsg(tesseract::motion_planners::OMPLSolverConfig& config, const profile_msgs::OMPLSolverConfig& msg)
{
  if (const auto planning_time = optionalElement(msg.planning_time, "planning_time"))
  {
    if (*planning_time <= 0)
      throw std::invalid_argument("planning_time must be positive");
    config.planning_time = *planning_time;
  }
  if (const auto max_solutions = optionalElement(msg.max_solutions, "max_solutions"))
  {
    if (*max_solutions <= 0)
      throw std::invalid_argument("max_solutions must be positive");
    config.max_solutions = *max_solutions;
  }
  assignIfPresent(config.simplify, msg.simplify, "simplify");
  assignIfPresent(config.optimize, msg.optimize, "optimize");

  // An empty list keeps the planners `config` already has; a non-empty one replaces them.
  if (!msg.planners.empty())
  {
    config.planners.clear();
    for (const auto& planner_msg : msg.planners)
      config.planners.push_back(fromMsg(planner_msg));
  }
}
}  // namespace

profile_msgs::OMPLSolverConfig toMsg(const tesseract::motion_planners::OMPLSolverConfig& config)
{
  profile_msgs::OMPLSolverConfig msg;
  msg.planning_time = { config.planning_time };
  msg.max_solutions = { config.max_solutions };
  msg.simplify = { config.simplify };
  msg.optimize = { config.optimize };

  for (const auto& planner : config.planners)
  {
    if (planner == nullptr)
      throw std::invalid_argument("OMPLSolverConfig contains a null planner entry");
    msg.planners.push_back(toMsg(*planner));
  }

  return msg;
}

tesseract::motion_planners::OMPLSolverConfig fromMsg(const profile_msgs::OMPLSolverConfig& msg)
{
  // A default-constructed config: every field the message omits keeps its Tesseract default.
  tesseract::motion_planners::OMPLSolverConfig config;
  applyMsg(config, msg);
  return config;
}

profile_msgs::OMPLRealVectorMoveProfile toMsg(const tesseract::motion_planners::OMPLRealVectorMoveProfile& profile)
{
  profile_msgs::OMPLRealVectorMoveProfile msg;
  msg.solver_config = { toMsg(profile.solver_config) };
  msg.contact_manager_config = { toMsg(profile.contact_manager_config) };
  msg.collision_check_config = { toMsg(profile.collision_check_config) };
  return msg;
}

std::shared_ptr<tesseract::motion_planners::OMPLRealVectorMoveProfile>
fromMsg(const profile_msgs::OMPLRealVectorMoveProfile& msg)
{
  // The default-constructed profile carries the Tesseract defaults; a config the message omits keeps them.
  auto profile = std::make_shared<tesseract::motion_planners::OMPLRealVectorMoveProfile>();
  // Each config the message carries is applied onto the profile's own copy, field by field.
  if (const auto* solver_config = optionalMessage(msg.solver_config, "solver_config"))
    applyMsg(profile->solver_config, *solver_config);
  if (const auto* contact_manager_config = optionalMessage(msg.contact_manager_config, "contact_manager_config"))
    applyMsg(profile->contact_manager_config, *contact_manager_config);
  if (const auto* collision_check_config = optionalMessage(msg.collision_check_config, "collision_check_config"))
    applyMsg(profile->collision_check_config, *collision_check_config);
  return profile;
}

profile_msgs::MinLengthProfile toMsg(const tesseract::task_composer::MinLengthProfile& profile)
{
  profile_msgs::MinLengthProfile msg;
  msg.min_length = { profile.min_length };
  return msg;
}

std::shared_ptr<tesseract::task_composer::MinLengthProfile> fromMsg(const profile_msgs::MinLengthProfile& msg)
{
  auto profile = std::make_shared<tesseract::task_composer::MinLengthProfile>();
  if (const auto min_length = optionalElement(msg.min_length, "min_length"))
  {
    if (*min_length <= 0)
      throw std::invalid_argument("MinLengthProfile min_length must be positive");
    profile->min_length = static_cast<long>(*min_length);
  }
  return profile;
}

profile_msgs::ProfilePoly toMsg(const tesseract::common::Profile& profile)
{
  namespace planners = tesseract::motion_planners;
  profile_msgs::ProfilePoly msg;
  const auto* p = &profile;

  // Each branch fills exactly one alternative. The order does not matter: the profile classes
  // below are unrelated to each other (the seven Simple planner classes and the float and
  // double Descartes classes are siblings, not bases of one another).
  if (const auto* v = dynamic_cast<const planners::TrajOptDefaultMoveProfile*>(p))
    msg.trajopt_default_move.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::TrajOptDefaultCompositeProfile*>(p))
    msg.trajopt_default_composite.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::TrajOptOSQPSolverProfile*>(p))
    msg.trajopt_osqp_solver.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::TrajOptIfoptDefaultMoveProfile*>(p))
    msg.trajopt_ifopt_default_move.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::TrajOptIfoptDefaultCompositeProfile*>(p))
    msg.trajopt_ifopt_default_composite.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::TrajOptIfoptOSQPSolverProfile*>(p))
    msg.trajopt_ifopt_osqp_solver.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::OMPLRealVectorMoveProfile*>(p))
    msg.ompl_real_vector_move.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::DescartesDefaultMoveProfile<float>*>(p))
    msg.descartes_default_move_float.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::DescartesDefaultMoveProfile<double>*>(p))
    msg.descartes_default_move_double.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::DescartesLadderGraphSolverProfile<float>*>(p))
    msg.descartes_ladder_graph_solver_float.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::DescartesLadderGraphSolverProfile<double>*>(p))
    msg.descartes_ladder_graph_solver_double.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::SimplePlannerFixedSizeMoveProfile*>(p))
    msg.simple_fixed_size.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::SimplePlannerFixedSizeAssignMoveProfile*>(p))
    msg.simple_fixed_size_assign.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::SimplePlannerFixedSizeAssignNoIKMoveProfile*>(p))
    msg.simple_fixed_size_assign_no_ik.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::SimplePlannerLVSMoveProfile*>(p))
    msg.simple_lvs.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::SimplePlannerLVSAssignMoveProfile*>(p))
    msg.simple_lvs_assign.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::SimplePlannerLVSAssignNoIKMoveProfile*>(p))
    msg.simple_lvs_assign_no_ik.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const planners::SimplePlannerLVSNoIKMoveProfile*>(p))
    msg.simple_lvs_no_ik.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const tesseract::task_composer::MinLengthProfile*>(p))
    msg.min_length.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<const tesseract::task_composer::ContactCheckProfile*>(p))
    msg.contact_check.push_back(toMsg(*v));
  else if (const auto* v = dynamic_cast<
               const tesseract::time_parameterization::IterativeSplineParameterizationCompositeProfile*>(p))
    msg.iterative_spline_composite.push_back(toMsg(*v));
  else if (const auto* v =
               dynamic_cast<const tesseract::time_parameterization::IterativeSplineParameterizationMoveProfile*>(p))
    msg.iterative_spline_move.push_back(toMsg(*v));
  else
    throw std::invalid_argument("Unsupported concrete Tesseract profile type");
  return msg;
}

tesseract::common::Profile::ConstPtr fromMsg(const profile_msgs::ProfilePoly& msg)
{
  namespace planners = tesseract::motion_planners;

  const std::size_t alternatives =
      msg.trajopt_default_move.size() + msg.trajopt_default_composite.size() + msg.trajopt_osqp_solver.size() +
      msg.trajopt_ifopt_default_move.size() + msg.trajopt_ifopt_default_composite.size() +
      msg.trajopt_ifopt_osqp_solver.size() + msg.ompl_real_vector_move.size() +
      msg.descartes_default_move_float.size() + msg.descartes_default_move_double.size() +
      msg.descartes_ladder_graph_solver_float.size() + msg.descartes_ladder_graph_solver_double.size() +
      msg.simple_fixed_size.size() + msg.simple_fixed_size_assign.size() + msg.simple_fixed_size_assign_no_ik.size() +
      msg.simple_lvs.size() + msg.simple_lvs_assign.size() + msg.simple_lvs_assign_no_ik.size() +
      msg.simple_lvs_no_ik.size() + msg.min_length.size() + msg.contact_check.size() +
      msg.iterative_spline_composite.size() + msg.iterative_spline_move.size();
  if (alternatives != 1)
    throw std::invalid_argument("ProfilePoly must contain exactly one profile alternative");

  if (!msg.trajopt_default_move.empty())
    return fromMsg(msg.trajopt_default_move.front());
  if (!msg.trajopt_default_composite.empty())
    return fromMsg(msg.trajopt_default_composite.front());
  if (!msg.trajopt_osqp_solver.empty())
    return fromMsg(msg.trajopt_osqp_solver.front());
  if (!msg.trajopt_ifopt_default_move.empty())
    return fromMsg(msg.trajopt_ifopt_default_move.front());
  if (!msg.trajopt_ifopt_default_composite.empty())
    return fromMsg(msg.trajopt_ifopt_default_composite.front());
  if (!msg.trajopt_ifopt_osqp_solver.empty())
    return fromMsg(msg.trajopt_ifopt_osqp_solver.front());
  if (!msg.ompl_real_vector_move.empty())
    return fromMsg(msg.ompl_real_vector_move.front());
  if (!msg.descartes_default_move_float.empty())
    return descartesMoveProfileFromMsg<float>(msg.descartes_default_move_float.front());
  if (!msg.descartes_default_move_double.empty())
    return descartesMoveProfileFromMsg<double>(msg.descartes_default_move_double.front());
  if (!msg.descartes_ladder_graph_solver_float.empty())
    return descartesSolverProfileFromMsg<float>(msg.descartes_ladder_graph_solver_float.front());
  if (!msg.descartes_ladder_graph_solver_double.empty())
    return descartesSolverProfileFromMsg<double>(msg.descartes_ladder_graph_solver_double.front());
  if (!msg.simple_fixed_size.empty())
    return fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeMoveProfile>(msg.simple_fixed_size.front());
  if (!msg.simple_fixed_size_assign.empty())
    return fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeAssignMoveProfile>(
        msg.simple_fixed_size_assign.front());
  if (!msg.simple_fixed_size_assign_no_ik.empty())
    return fixedSizeProfileFromMsg<planners::SimplePlannerFixedSizeAssignNoIKMoveProfile>(
        msg.simple_fixed_size_assign_no_ik.front());
  if (!msg.simple_lvs.empty())
    return lvsProfileFromMsg<planners::SimplePlannerLVSMoveProfile>(msg.simple_lvs.front());
  if (!msg.simple_lvs_assign.empty())
    return lvsProfileFromMsg<planners::SimplePlannerLVSAssignMoveProfile>(msg.simple_lvs_assign.front());
  if (!msg.simple_lvs_assign_no_ik.empty())
    return lvsProfileFromMsg<planners::SimplePlannerLVSAssignNoIKMoveProfile>(msg.simple_lvs_assign_no_ik.front());
  if (!msg.simple_lvs_no_ik.empty())
    return lvsProfileFromMsg<planners::SimplePlannerLVSNoIKMoveProfile>(msg.simple_lvs_no_ik.front());
  if (!msg.min_length.empty())
    return fromMsg(msg.min_length.front());
  if (!msg.contact_check.empty())
    return fromMsg(msg.contact_check.front());
  if (!msg.iterative_spline_composite.empty())
    return fromMsg(msg.iterative_spline_composite.front());
  return fromMsg(msg.iterative_spline_move.front());
}

profile_msgs::ProfileDictionary toMsg(const tesseract::common::ProfileDictionary& profiles)
{
  struct Item
  {
    std::string profile_namespace;
    std::size_t profile_rank;
    std::string profile_name;
    tesseract::common::Profile::ConstPtr profile;
  };

  std::vector<Item> items;
  for (const auto& [profile_namespace, keyed_profiles] : profiles.getAllProfileEntries())
  {
    for (const auto& [profile_key, named_profiles] : keyed_profiles)
    {
      for (const auto& [profile_name, profile] : named_profiles)
      {
        if (profile == nullptr)
          throw std::invalid_argument("ProfileDictionary contains a null profile");
        items.push_back({ profile_namespace, getProfileRank(*profile), profile_name, profile });
      }
    }
  }

  // ProfileDictionary is backed by unordered containers. Sorting produces a
  // reproducible wire representation without depending on implementation hashes.
  std::sort(items.begin(), items.end(), [](const Item& lhs, const Item& rhs) {
    return std::tie(lhs.profile_namespace, lhs.profile_rank, lhs.profile_name) <
           std::tie(rhs.profile_namespace, rhs.profile_rank, rhs.profile_name);
  });

  profile_msgs::ProfileDictionary msg;
  for (const Item& item : items)
  {
    profile_msgs::ProfileEntry entry;
    entry.profile_namespace = item.profile_namespace;
    entry.profile_name = item.profile_name;
    entry.profile = toMsg(*item.profile);
    msg.entries.push_back(std::move(entry));
  }
  return msg;
}

tesseract::common::ProfileDictionary fromMsg(const profile_msgs::ProfileDictionary& msg)
{
  tesseract::common::ProfileDictionary profiles;
  std::set<std::tuple<std::string, std::size_t, std::string>> seen;

  for (const auto& entry : msg.entries)
  {
    if (entry.profile_namespace.empty())
      throw std::invalid_argument("Profile namespace must not be empty");
    if (entry.profile_name.empty())
      throw std::invalid_argument("Profile name must not be empty");

    // Name the entry in the error: a dictionary can hold dozens, and the planner-side message
    // alone ("max_iter must be positive") would not say which one it came from.
    tesseract::common::Profile::ConstPtr profile;
    try
    {
      profile = fromMsg(entry.profile);
    }
    catch (const std::invalid_argument& e)
    {
      throw std::invalid_argument(entry.profile_namespace + "/" + entry.profile_name + ": " + e.what());
    }
    const auto key = std::make_tuple(entry.profile_namespace, profile->getKey(), entry.profile_name);
    if (!seen.insert(key).second)
      throw std::invalid_argument("Duplicate profile dictionary entry: " + entry.profile_namespace + "/" +
                                  entry.profile_name);
    profiles.addProfile(entry.profile_namespace, entry.profile_name, profile);
  }
  return profiles;
}
}  // namespace tesseract_planning_conversions
