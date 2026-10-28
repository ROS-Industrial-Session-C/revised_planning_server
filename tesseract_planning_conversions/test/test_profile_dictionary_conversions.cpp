#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>

#include <tesseract_planning_conversions/profile_conversions.hpp>

namespace
{
constexpr const char* PROFILE_NAMESPACE = "TrajOptMotionPlannerTask";
constexpr const char* PROFILE_NAME = "TEST_PROFILE";
}  // namespace

TEST(ProfileDictionaryConversions, RoundTripWithSharedNameAcrossCategories)
{
  auto move_profile = std::make_shared<tesseract::motion_planners::TrajOptDefaultMoveProfile>();
  move_profile->cartesian_cost_config.enabled = true;

  auto composite_profile = std::make_shared<tesseract::motion_planners::TrajOptDefaultCompositeProfile>();
  composite_profile->smooth_accelerations = false;
  composite_profile->smooth_jerks = false;

  tesseract::common::ProfileDictionary input;
  input.addProfile(PROFILE_NAMESPACE, PROFILE_NAME, move_profile);
  input.addProfile(PROFILE_NAMESPACE, PROFILE_NAME, composite_profile);

  const auto msg = tesseract_planning_conversions::toMsg(input);
  ASSERT_EQ(msg.entries.size(), 2U);

  const auto output = tesseract_planning_conversions::fromMsg(msg);
  const auto output_move =
      output.getProfile<tesseract::motion_planners::TrajOptMoveProfile>(PROFILE_NAMESPACE, PROFILE_NAME);
  const auto output_composite =
      output.getProfile<tesseract::motion_planners::TrajOptCompositeProfile>(PROFILE_NAMESPACE, PROFILE_NAME);

  const auto typed_move =
      std::dynamic_pointer_cast<const tesseract::motion_planners::TrajOptDefaultMoveProfile>(output_move);
  const auto typed_composite =
      std::dynamic_pointer_cast<const tesseract::motion_planners::TrajOptDefaultCompositeProfile>(output_composite);
  ASSERT_NE(typed_move, nullptr);
  ASSERT_NE(typed_composite, nullptr);
  EXPECT_EQ(*move_profile, *typed_move);
  EXPECT_EQ(*composite_profile, *typed_composite);
  EXPECT_EQ(msg, tesseract_planning_conversions::toMsg(output));
}

TEST(ProfileDictionaryConversions, RejectsInvalidProfilePoly)
{
  tesseract_planning_profile_msgs::msg::ProfilePoly empty;
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(empty), std::invalid_argument);

  tesseract_planning_profile_msgs::msg::ProfilePoly multiple;
  multiple.trajopt_default_move.emplace_back();
  multiple.trajopt_default_composite.emplace_back();
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(multiple), std::invalid_argument);

}

TEST(ProfileDictionaryConversions, RejectsDuplicateDictionaryKey)
{
  tesseract_planning_profile_msgs::msg::ProfileEntry entry;
  entry.profile_namespace = PROFILE_NAMESPACE;
  entry.profile_name = PROFILE_NAME;
  entry.profile.trajopt_default_move.emplace_back();

  tesseract_planning_profile_msgs::msg::ProfileDictionary msg;
  msg.entries = { entry, entry };
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(msg), std::invalid_argument);
}

TEST(ProfileDictionaryConversions, ErrorNamesTheOffendingEntry)
{
  tesseract_planning_profile_msgs::msg::OMPLRealVectorMoveProfile profile;
  profile.solver_config = { tesseract_planning_profile_msgs::msg::OMPLSolverConfig() };
  profile.solver_config.front().planning_time = { 0.0 };

  tesseract_planning_profile_msgs::msg::ProfileEntry entry;
  entry.profile_namespace = "OMPLMotionPlannerTask";
  entry.profile_name = "BAD_ONE";
  entry.profile.ompl_real_vector_move = { profile };

  tesseract_planning_profile_msgs::msg::ProfileDictionary msg;
  msg.entries = { entry };

  try
  {
    tesseract_planning_conversions::fromMsg(msg);
    FAIL() << "expected std::invalid_argument";
  }
  catch (const std::invalid_argument& error)
  {
    const std::string what = error.what();
    EXPECT_NE(what.find("OMPLMotionPlannerTask/BAD_ONE"), std::string::npos) << what;
    EXPECT_NE(what.find("planning_time must be positive"), std::string::npos) << what;
  }
}
