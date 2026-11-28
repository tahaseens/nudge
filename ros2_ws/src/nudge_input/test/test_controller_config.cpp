#include <gtest/gtest.h>

#include "nudge_input/controller_config.hpp"

TEST(ControllerConfig, LoadsConfiguredDeadzoneAndPreservesUnresolvedFilter) {
  const auto config = nudge::ControllerConfigLoader::load(NUDGE_CONTROLLER_CONFIG);
  ASSERT_TRUE(config.deadzone.has_value());
  EXPECT_GT(*config.deadzone, 0.0);
  EXPECT_LT(*config.deadzone, 1.0);
  EXPECT_FALSE(config.filter_alpha.has_value());
}

TEST(ControllerConfig, LoadsExplicitSemanticMapping) {
  const auto config = nudge::ControllerConfigLoader::load(NUDGE_CONTROLLER_CONFIG);
  EXPECT_EQ(config.dpad_up_label, "MOTION");
  EXPECT_EQ(config.dpad_right_label, "PLAN");
  EXPECT_EQ(config.dpad_down_label, "GOAL");
  EXPECT_EQ(config.dpad_left_label, "AUTHORITY");
}
