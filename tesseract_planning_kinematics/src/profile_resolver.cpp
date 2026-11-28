#include "tesseract_planning_kinematics/profile_resolver.hpp"

#include <stdexcept>
#include <string>

#include <tesseract/common/profile.h>
#include <tesseract_planning_conversions/profile_conversions.hpp>

namespace tesseract_planning_kinematics
{
tesseract_planning_profile_msgs::msg::ProfileDictionary
resolveProfiles(const tesseract_planning_profile_msgs::msg::ProfileDictionary& profiles)
{
  tesseract_planning_profile_msgs::msg::ProfileDictionary effective;
  for (const auto& entry : profiles.entries)
  {
    try
    {
      auto resolved = entry;
      resolved.profile =
          tesseract_planning_conversions::toMsg(*tesseract_planning_conversions::fromMsg(entry.profile));
      effective.entries.push_back(std::move(resolved));
    }
    catch (const std::exception& e)
    {
      throw std::invalid_argument(entry.profile_namespace + "/" + entry.profile_name + ": " + e.what());
    }
  }
  return effective;
}
}  // namespace tesseract_planning_kinematics
