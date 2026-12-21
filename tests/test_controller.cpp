#include <gtest/gtest.h>

#include <chrono>
#include <limits>

#include "pidstack/controller.hpp"

namespace {

using pidstack::AntiWindup;
using pidstack::Controller;
using pidstack::RateLimiterConfig;

TEST(Controller, HoldsTargetAndAcceptsChronoWithoutOutputRate) {
  Controller<double> controller({.pid = {.kp = 2.0}, .output_bounds = {-3, 3}});
  controller.set_target(2);
  EXPECT_DOUBLE_EQ(controller.update(0.0, std::chrono::milliseconds{100}), 3);
  EXPECT_DOUBLE_EQ(controller.update(1.0, 0.1), 2);
  controller.reset(-2, 0);
  EXPECT_DOUBLE_EQ(controller.update(0, 0.1), -3);
}

TEST(Controller, AppliesAsymmetricRatesFromTheAdoptedOutput) {
  Controller<float, AntiWindup::none, true> controller(
      {.pid = {.kp = 1}, .output_bounds = {-10, 10}, .output_rate = {2, 1}});
  controller.set_target(10);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), 1);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), 2);
  controller.set_target(-10);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), 1.5f);
}

TEST(Controller, DisjointAmplitudeWinsAndBecomesNextSlewOrigin) {
  Controller<double, AntiWindup::none, true> controller(
      {.pid = {.kp = 1},
       .output_rate = RateLimiterConfig<double>::symmetric(1)});
  controller.reset(0, 0, 10);
  auto config = controller.config();
  config.output_bounds = {-2, 2};
  ASSERT_TRUE(controller.configure(config));
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 2);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 1);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 0);

  controller.reset(0, 0, -10);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), -2);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), -1);
}

TEST(Controller, AntiWindupUsesTheSameEffectiveIntervalAsOutput) {
  Controller<double, AntiWindup::partial_integration, true> controller(
      {.pid = {.ki = 1}, .output_bounds = {-3, 3}, .output_rate = {1, 1}});
  controller.set_target(10);
  // Natural increment would be +10 each time. The slew upper endpoint first
  // permits +1, and then +1. Shrinking the amplitude forces adoption of 0.
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 1);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 2);
  auto config = controller.config();
  config.output_bounds = {0, 0};
  ASSERT_TRUE(controller.configure(config));
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 0);
  // Widen both limits and apply zero error to expose the stored integral.
  config.output_bounds = {-100, 100};
  config.output_rate = {100, 100};
  ASSERT_TRUE(controller.configure(config));
  controller.set_target(0);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 2);
}

TEST(Controller, RejectsInvalidConfigurationWithoutChangingAnyState) {
  Controller<double, AntiWindup::none, true> controller(
      {.pid = {.ki = 1}, .output_bounds = {-10, 10}, .output_rate = {1, 1}});
  controller.set_target(1);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 1);
  auto bad = controller.config();
  bad.pid.ki = 0;  // A partial apply would clear the existing integral.
  bad.output_bounds = {-3, 3};
  bad.output_rate.rise_rate = -1;
  EXPECT_FALSE(controller.configure(bad));
  EXPECT_DOUBLE_EQ(controller.config().pid.ki, 1);
  EXPECT_DOUBLE_EQ(controller.config().output_bounds.upper, 10);
  EXPECT_DOUBLE_EQ(controller.config().output_rate.rise_rate, 1);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 2);
  bad = controller.config();
  bad.output_bounds = {2, 1};
  EXPECT_FALSE(controller.configure(bad));
  bad = controller.config();
  bad.pid.kp = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(controller.configure(bad));
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 3);
}

}  // namespace
