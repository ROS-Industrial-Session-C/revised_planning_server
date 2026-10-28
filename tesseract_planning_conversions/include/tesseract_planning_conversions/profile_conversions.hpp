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
#include <tesseract/motion_planners/ompl/ompl_solver_config.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>
#include <tesseract/motion_planners/trajopt/profile/trajopt_default_composite_profile.h>
#include <tesseract/motion_planners/trajopt/profile/trajopt_default_move_profile.h>
#include <tesseract/motion_planners/trajopt/trajopt_waypoint_config.h>
#include <trajopt_common/collision_types.h>

#include <tesseract_planning_profile_msgs/msg/collision_check_config.hpp>
#include <tesseract_planning_profile_msgs/msg/collision_coeff_data.hpp>
#include <tesseract_planning_profile_msgs/msg/contact_manager_config.hpp>
#include <tesseract_planning_profile_msgs/msg/contact_request.hpp>
#include <tesseract_planning_profile_msgs/msg/ompl_real_vector_move_profile.hpp>
#include <tesseract_planning_profile_msgs/msg/ompl_solver_config.hpp>
#include <tesseract_planning_profile_msgs/msg/ompl_planner_configurator_poly.hpp>
#include <tesseract_planning_profile_msgs/msg/bi_trrt_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/bkpiece1_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/est_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/kpiece1_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/lazy_pr_mstar_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/lbkpiece1_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/prm_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/pr_mstar_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/rrt_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/rrt_connect_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/rr_tstar_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/sbl_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/spars_configurator.hpp>
#include <tesseract_planning_profile_msgs/msg/trrt_configurator.hpp>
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

/// Convert an OMPL BiTRRT planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::BiTRRTConfigurator
toMsg(const tesseract::motion_planners::BiTRRTConfigurator& configurator);

/// Construct an OMPL BiTRRT planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::BiTRRTConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::BiTRRTConfigurator& msg);

/// Convert an OMPL BKPIECE1 planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::BKPIECE1Configurator
toMsg(const tesseract::motion_planners::BKPIECE1Configurator& configurator);

/// Construct an OMPL BKPIECE1 planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::BKPIECE1Configurator>
fromMsg(const tesseract_planning_profile_msgs::msg::BKPIECE1Configurator& msg);

/// Convert an OMPL EST planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::ESTConfigurator
toMsg(const tesseract::motion_planners::ESTConfigurator& configurator);

/// Construct an OMPL EST planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::ESTConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::ESTConfigurator& msg);

/// Convert an OMPL KPIECE1 planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::KPIECE1Configurator
toMsg(const tesseract::motion_planners::KPIECE1Configurator& configurator);

/// Construct an OMPL KPIECE1 planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::KPIECE1Configurator>
fromMsg(const tesseract_planning_profile_msgs::msg::KPIECE1Configurator& msg);

/// Convert an OMPL LazyPRMstar planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::LazyPRMstarConfigurator
toMsg(const tesseract::motion_planners::LazyPRMstarConfigurator& configurator);

/// Construct an OMPL LazyPRMstar planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::LazyPRMstarConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::LazyPRMstarConfigurator& msg);

/// Convert an OMPL LBKPIECE1 planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::LBKPIECE1Configurator
toMsg(const tesseract::motion_planners::LBKPIECE1Configurator& configurator);

/// Construct an OMPL LBKPIECE1 planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::LBKPIECE1Configurator>
fromMsg(const tesseract_planning_profile_msgs::msg::LBKPIECE1Configurator& msg);

/// Convert an OMPL PRM planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::PRMConfigurator
toMsg(const tesseract::motion_planners::PRMConfigurator& configurator);

/// Construct an OMPL PRM planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::PRMConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::PRMConfigurator& msg);

/// Convert an OMPL PRMstar planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::PRMstarConfigurator
toMsg(const tesseract::motion_planners::PRMstarConfigurator& configurator);

/// Construct an OMPL PRMstar planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::PRMstarConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::PRMstarConfigurator& msg);

/// Convert an OMPL RRT planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::RRTConfigurator
toMsg(const tesseract::motion_planners::RRTConfigurator& configurator);

/// Construct an OMPL RRT planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::RRTConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::RRTConfigurator& msg);

/// Convert an OMPL RRTConnect planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::RRTConnectConfigurator
toMsg(const tesseract::motion_planners::RRTConnectConfigurator& configurator);

/// Construct an OMPL RRTConnect planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::RRTConnectConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::RRTConnectConfigurator& msg);

/// Convert an OMPL RRTstar planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::RRTstarConfigurator
toMsg(const tesseract::motion_planners::RRTstarConfigurator& configurator);

/// Construct an OMPL RRTstar planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::RRTstarConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::RRTstarConfigurator& msg);

/// Convert an OMPL SBL planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::SBLConfigurator
toMsg(const tesseract::motion_planners::SBLConfigurator& configurator);

/// Construct an OMPL SBL planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::SBLConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::SBLConfigurator& msg);

/// Convert an OMPL SPARS planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::SPARSConfigurator
toMsg(const tesseract::motion_planners::SPARSConfigurator& configurator);

/// Construct an OMPL SPARS planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::SPARSConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::SPARSConfigurator& msg);

/// Convert an OMPL TRRT planner configurator to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::TRRTConfigurator
toMsg(const tesseract::motion_planners::TRRTConfigurator& configurator);

/// Construct an OMPL TRRT planner configurator from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::TRRTConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::TRRTConfigurator& msg);

/**
 * @brief Convert an OMPL planner configurator to the ROS closed union.
 * @throws std::invalid_argument if the concrete configurator type is unsupported.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::OMPLPlannerConfiguratorPoly
toMsg(const tesseract::motion_planners::OMPLPlannerConfigurator& configurator);

/**
 * @brief Construct an OMPL planner configurator from the ROS closed union.
 * @throws std::invalid_argument unless exactly one supported configurator alternative is present.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::OMPLPlannerConfigurator>
fromMsg(const tesseract_planning_profile_msgs::msg::OMPLPlannerConfiguratorPoly& msg);

/// Convert an OMPL solver configuration to ROS.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::OMPLSolverConfig
toMsg(const tesseract::motion_planners::OMPLSolverConfig& config);

/**
 * @brief Convert a ROS OMPL solver configuration to Tesseract.
 * @throws std::invalid_argument if planning_time is not positive or max_solutions is not
 *         positive.
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract::motion_planners::OMPLSolverConfig
fromMsg(const tesseract_planning_profile_msgs::msg::OMPLSolverConfig& msg);

/// Convert an OMPL real vector move profile to its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
tesseract_planning_profile_msgs::msg::OMPLRealVectorMoveProfile
toMsg(const tesseract::motion_planners::OMPLRealVectorMoveProfile& profile);

/// Construct an OMPL real vector move profile from its typed ROS message.
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
std::shared_ptr<tesseract::motion_planners::OMPLRealVectorMoveProfile>
fromMsg(const tesseract_planning_profile_msgs::msg::OMPLRealVectorMoveProfile& msg);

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

/**
 * @name Apply onto an existing object
 *
 * Every optional message field (a bounded sequence of at most one element) that the message carries
 * overwrites the matching field of `target`; a field the message leaves out keeps the value `target`
 * already has. `fromMsg` for the same type is this applied to a default-constructed object.
 * @throws std::invalid_argument for a value that is out of range.
 * @{
 */
TESSERACT_PLANNING_CONVERSIONS_PUBLIC
void applyMsg(tesseract::motion_planners::TrajOptCartesianWaypointConfig& target,
              const tesseract_planning_profile_msgs::msg::TrajOptCartesianWaypointConfig& msg);

TESSERACT_PLANNING_CONVERSIONS_PUBLIC
void applyMsg(tesseract::motion_planners::TrajOptJointWaypointConfig& target,
              const tesseract_planning_profile_msgs::msg::TrajOptJointWaypointConfig& msg);

TESSERACT_PLANNING_CONVERSIONS_PUBLIC
void applyMsg(trajopt_common::CollisionCoeffData& target, const tesseract_planning_profile_msgs::msg::CollisionCoeffData& msg);

TESSERACT_PLANNING_CONVERSIONS_PUBLIC
void applyMsg(tesseract::collision::ContactManagerConfig& target, const tesseract_planning_profile_msgs::msg::ContactManagerConfig& msg);

TESSERACT_PLANNING_CONVERSIONS_PUBLIC
void applyMsg(tesseract::collision::ContactRequest& target, const tesseract_planning_profile_msgs::msg::ContactRequest& msg);

TESSERACT_PLANNING_CONVERSIONS_PUBLIC
void applyMsg(tesseract::collision::CollisionCheckConfig& target, const tesseract_planning_profile_msgs::msg::CollisionCheckConfig& msg);

TESSERACT_PLANNING_CONVERSIONS_PUBLIC
void applyMsg(trajopt_common::TrajOptCollisionConfig& target, const tesseract_planning_profile_msgs::msg::TrajOptCollisionConfig& msg);
/** @} */
}  // namespace tesseract_planning_conversions

#endif  // TESSERACT_PLANNING_CONVERSIONS__PROFILE_CONVERSIONS_HPP_
