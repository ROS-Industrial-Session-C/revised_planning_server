#pragma once

#include <tesseract_planning_profile_msgs/msg/profile_dictionary.hpp>

namespace tesseract_planning_kinematics
{
/**
 * @brief The effective settings of every entry, as the planning server would use them.
 *
 * Each entry goes through the server's converters (message -> Tesseract profile -> message). This
 * also covers how they treat a nested block that a message sets only in part: in some profiles the
 * other settings of the block keep the profile's values, in others the whole block is replaced.
 *
 * @throws std::invalid_argument naming the entry, for settings the server would reject.
 */
tesseract_planning_profile_msgs::msg::ProfileDictionary
resolveProfiles(const tesseract_planning_profile_msgs::msg::ProfileDictionary& profiles);
}  // namespace tesseract_planning_kinematics
