#ifndef TESSERACT_PLANNING_CONVERSIONS__PROFILE_CONVERSIONS_HPP_
#define TESSERACT_PLANNING_CONVERSIONS__PROFILE_CONVERSIONS_HPP_

/**
 * @file profile_conversions.hpp
 * @brief Converts between Tesseract planning objects and their typed ROS 2 messages.
 *
 * Both conversion directions validate their inputs and throw std::invalid_argument
 * when an input cannot safely represent its destination object.
 */

#include <memory>

#include <tesseract/common/profile_dictionary.h>
#include <tesseract/collision/types.h>
#include <tesseract/motion_planners/trajopt/profile/trajopt_default_composite_profile.h>
#include <tesseract/motion_planners/trajopt/profile/trajopt_default_move_profile.h>
#include <tesseract/motion_planners/trajopt/trajopt_waypoint_config.h>
#include <trajopt_common/collision_types.h>

#include <tesseract_planning_profile_msgs/msg/collision_check_config.hpp>
#include <tesseract_planning_profile_msgs/msg/collision_coeff_data.hpp>
#include <tesseract_planning_profile_msgs/msg/contact_manager_config.hpp>
#include <tesseract_planning_profile_msgs/msg/contact_request.hpp>
#include <tesseract_planning_profile_msgs/msg/profile_dictionary.hpp>
#include <tesseract_planning_profile_msgs/msg/profile_poly.hpp>
#include <tesseract_planning_profile_msgs/msg/traj_opt_cartesian_waypoint_config.hpp>
#include <tesseract_planning_profile_msgs/msg/traj_opt_collision_config.hpp>
#include <tesseract_planning_profile_msgs/msg/traj_opt_default_composite_profile.hpp>
#include <tesseract_planning_profile_msgs/msg/traj_opt_default_move_profile.hpp>
#include <tesseract_planning_profile_msgs/msg/traj_opt_joint_waypoint_config.hpp>

#include <tesseract_planning_conversions/visibility_control.hpp>

namespace tesseract_planning_conversions
{
/// Convert a TrajOpt Cartesian waypoint configuration to its ROS representation.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::TrajOptCartesianWaypointConfig
toMsg(const tesseract::motion_planners::TrajOptCartesianWaypointConfig& config);

/**
 * @brief Convert a ROS Cartesian waypoint configuration to Tesseract.
 * @throws std::invalid_argument if a coefficient or tolerance is not finite.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::motion_planners::TrajOptCartesianWaypointConfig
fromMsg(const tesseract_planning_profile_msgs::msg::TrajOptCartesianWaypointConfig& msg);

/// Convert a TrajOpt joint waypoint configuration to its ROS representation.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::TrajOptJointWaypointConfig
toMsg(const tesseract::motion_planners::TrajOptJointWaypointConfig& config);

/**
 * @brief Convert a ROS joint waypoint configuration to Tesseract.
 * @throws std::invalid_argument if a coefficient or tolerance is not finite.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::motion_planners::TrajOptJointWaypointConfig
fromMsg(const tesseract_planning_profile_msgs::msg::TrajOptJointWaypointConfig& msg);

/// Convert pair-specific TrajOpt collision coefficients to a ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::CollisionCoeffData
toMsg(const trajopt_common::CollisionCoeffData& config);

/**
 * @brief Convert ROS collision coefficients to TrajOpt collision coefficient data.
 * @throws std::invalid_argument for non-finite coefficients or duplicate link pairs.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
trajopt_common::CollisionCoeffData
fromMsg(const tesseract_planning_profile_msgs::msg::CollisionCoeffData& msg);

/**
 * @brief Convert a Tesseract contact-manager override configuration to ROS.
 *
 * An unset default margin becomes an empty bounded sequence; an explicitly set
 * margin, including zero, becomes a sequence containing one value.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::ContactManagerConfig
toMsg(const tesseract::collision::ContactManagerConfig& config);

/**
 * @brief Convert a ROS contact-manager override configuration to Tesseract.
 * @throws std::invalid_argument for invalid override modes, values, names, or duplicate entries.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::collision::ContactManagerConfig
fromMsg(const tesseract_planning_profile_msgs::msg::ContactManagerConfig& msg);

/**
 * @brief Convert a Tesseract contact request to ROS.
 * @throws std::invalid_argument if the request contains an executable ContactResultValidator callback.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::ContactRequest
toMsg(const tesseract::collision::ContactRequest& request);

/**
 * @brief Convert a ROS contact request to Tesseract.
 * @throws std::invalid_argument for an unknown test type or invalid contact limit.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::collision::ContactRequest
fromMsg(const tesseract_planning_profile_msgs::msg::ContactRequest& msg);

/// Convert a Tesseract collision-check configuration to ROS.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::CollisionCheckConfig
toMsg(const tesseract::collision::CollisionCheckConfig& config);

/**
 * @brief Convert a ROS collision-check configuration to Tesseract.
 * @throws std::invalid_argument for unknown modes or an invalid segment length.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::collision::CollisionCheckConfig
fromMsg(const tesseract_planning_profile_msgs::msg::CollisionCheckConfig& msg);

/// Convert a complete TrajOpt collision configuration to ROS.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::TrajOptCollisionConfig
toMsg(const trajopt_common::TrajOptCollisionConfig& config);

/**
 * @brief Convert a complete ROS TrajOpt collision configuration to Tesseract.
 * @throws std::invalid_argument if the collision buffer or contact count is invalid.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
trajopt_common::TrajOptCollisionConfig
fromMsg(const tesseract_planning_profile_msgs::msg::TrajOptCollisionConfig& msg);

/// Convert a TrajOpt default move profile to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::TrajOptDefaultMoveProfile
toMsg(const tesseract::motion_planners::TrajOptDefaultMoveProfile& profile);

/// Construct a TrajOpt default move profile from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::TrajOptDefaultMoveProfile>
fromMsg(const tesseract_planning_profile_msgs::msg::TrajOptDefaultMoveProfile& msg);

/// Convert a TrajOpt default composite profile to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::TrajOptDefaultCompositeProfile
toMsg(const tesseract::motion_planners::TrajOptDefaultCompositeProfile& profile);

/// Construct a TrajOpt default composite profile from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::TrajOptDefaultCompositeProfile>
fromMsg(const tesseract_planning_profile_msgs::msg::TrajOptDefaultCompositeProfile& msg);

/**
 * @brief Convert a supported concrete Tesseract profile to the ROS closed union.
 * @throws std::invalid_argument if the concrete profile type is unsupported.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::ProfilePoly
toMsg(const tesseract::common::Profile& profile);

/**
 * @brief Construct a concrete Tesseract profile from the ROS closed union.
 * @throws std::invalid_argument unless exactly one supported profile alternative is present.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::common::Profile::ConstPtr
fromMsg(const tesseract_planning_profile_msgs::msg::ProfilePoly& msg);

/**
 * @brief Convert a profile dictionary to a deterministically ordered ROS message.
 * @throws std::invalid_argument for null or unsupported concrete profiles.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::ProfileDictionary
toMsg(const tesseract::common::ProfileDictionary& profiles);

/**
 * @brief Construct a Tesseract profile dictionary from ROS entries.
 *
 * An entry is uniquely identified by its namespace, concrete profile base type,
 * and profile name. A move profile and composite profile may therefore share a
 * namespace and name.
 *
 * @throws std::invalid_argument for empty names, invalid profiles, or duplicate identities.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::common::ProfileDictionary
fromMsg(const tesseract_planning_profile_msgs::msg::ProfileDictionary& msg);
}  // namespace tesseract_planning_conversions

#endif  // TESSERACT_PLANNING_CONVERSIONS__PROFILE_CONVERSIONS_HPP_
