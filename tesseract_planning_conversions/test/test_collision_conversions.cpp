#include <gtest/gtest.h>

#include <memory>

#include <tesseract/collision/contact_result_validator.h>
#include <tesseract/collision/types.h>
#include <tesseract_planning_conversions/profile_conversions.hpp>

namespace
{
class AcceptAllValidator : public tesseract::collision::ContactResultValidator
{
public:
  bool operator()(const tesseract::collision::ContactResult&) const override { return true; }
};
}  // namespace

TEST(CollisionConversions, CompleteRoundTrip)
{
  trajopt_common::TrajOptCollisionConfig input(0.025, 2.5);
  input.enabled = true;
  input.contact_manager_config.pair_margin_override_type =
      tesseract::collision::CollisionMarginPairOverrideType::MODIFY;
  input.contact_manager_config.pair_margin_data.setCollisionMargin("tool0", "workpiece", 0.015);
  input.contact_manager_config.acm_override_type = tesseract::collision::ACMOverrideType::OR;
  input.contact_manager_config.acm.addAllowedCollision("wrist_3_link", "fixture", "process contact");
  input.contact_manager_config.modify_object_enabled["unused_guard"] = false;

  input.collision_check_config.contact_request.type = tesseract::collision::ContactTestType::LIMITED;
  input.collision_check_config.contact_request.calculate_penetration = false;
  input.collision_check_config.contact_request.calculate_distance = true;
  input.collision_check_config.contact_request.contact_limit = 4;
  input.collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;
  input.collision_check_config.longest_valid_segment_length = 0.0025;
  input.collision_check_config.check_program_mode =
      tesseract::collision::CollisionCheckProgramType::ALL_EXCEPT_START;
  input.collision_check_config.exit_condition = tesseract::collision::CollisionCheckExitType::ALL;

  input.collision_coeff_data.setCollisionCoeff("tool0", "workpiece", 8.0);
  input.collision_coeff_data.setCollisionCoeff("wrist_3_link", "fixture", 0.0);
  input.collision_margin_buffer = 0.02;
  input.max_num_cnt = 7;

  const auto msg = tesseract_planning_conversions::toMsg(input);
  const auto output = tesseract_planning_conversions::fromMsg(msg);

  EXPECT_EQ(input, output);
  EXPECT_EQ(msg, tesseract_planning_conversions::toMsg(output));
}

TEST(CollisionConversions, OptionalDefaultMargin)
{
  tesseract_planning_profile_msgs::msg::ContactManagerConfig msg;

  auto config = tesseract_planning_conversions::fromMsg(msg);
  EXPECT_FALSE(config.default_margin.has_value());
  EXPECT_TRUE(tesseract_planning_conversions::toMsg(config).default_margin.empty());

  msg.default_margin.push_back(0.0);
  config = tesseract_planning_conversions::fromMsg(msg);
  ASSERT_TRUE(config.default_margin.has_value());
  EXPECT_DOUBLE_EQ(config.default_margin.value(), 0.0);

  const auto output = tesseract_planning_conversions::toMsg(config);
  ASSERT_EQ(output.default_margin.size(), 1U);
  EXPECT_DOUBLE_EQ(output.default_margin.front(), 0.0);
}

TEST(CollisionConversions, RejectsInvalidInput)
{
  tesseract_planning_profile_msgs::msg::CollisionCheckConfig check_msg;
  check_msg.evaluator_type = { 255 };
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(check_msg), std::invalid_argument);

  tesseract_planning_profile_msgs::msg::ContactManagerConfig manager_msg;
  manager_msg.pair_margin_override_type = { tesseract_planning_profile_msgs::msg::ContactManagerConfig::PAIR_MARGIN_MODIFY };
  tesseract_planning_profile_msgs::msg::CollisionMarginPair first;
  first.first_link = "link_a";
  first.second_link = "link_b";
  first.margin = 0.01;
  auto duplicate = first;
  duplicate.first_link = "link_b";
  duplicate.second_link = "link_a";
  manager_msg.pair_margins = { first, duplicate };
  EXPECT_THROW(tesseract_planning_conversions::fromMsg(manager_msg), std::invalid_argument);

}

TEST(CollisionConversions, RejectsExecutableCallback)
{
  tesseract::collision::ContactRequest request;
  request.is_valid = std::make_shared<AcceptAllValidator>();
  EXPECT_THROW(tesseract_planning_conversions::toMsg(request), std::invalid_argument);
}
