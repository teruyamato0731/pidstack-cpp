#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <concepts>
#include <limits>
#include <type_traits>

#include "pidstack/controller.hpp"

namespace {

using pidstack::AntiWindup;
using pidstack::Controller;
using pidstack::controller_builder;
using pidstack::ControllerConfig;
using pidstack::OutputRate;
using pidstack::PidConfig;
using pidstack::Range;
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
  Controller<float, AntiWindup::none, OutputRate::slew> controller(
      {.pid = {.kp = 1}, .output_bounds = {-10, 10}, .output_rate = {2, 1}});
  controller.set_target(10);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), 1);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), 2);
  controller.set_target(-10);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), 1.5f);
}

TEST(Controller, DisjointAmplitudeWinsAndBecomesNextSlewOrigin) {
  Controller<double, AntiWindup::none, OutputRate::slew> controller(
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
  Controller<double, AntiWindup::partial_integration, OutputRate::slew>
      controller(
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
  Controller<double, AntiWindup::none, OutputRate::slew> controller(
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

template <class Config>
concept HasOutputRate = requires(Config config) { config.output_rate; };

static_assert(std::is_aggregate_v<ControllerConfig<double>>);
static_assert(std::is_aggregate_v<ControllerConfig<double, OutputRate::slew>>);
static_assert(!HasOutputRate<ControllerConfig<double>>);
static_assert(HasOutputRate<ControllerConfig<double, OutputRate::slew>>);

TEST(Controller, BulkModeIsExplicitAndFluentBuilderSelectsSlew) {
  constexpr ControllerConfig<double> plain{.pid = {.kp = 2}};
  static_assert(std::same_as<decltype(controller_builder(plain).build()),
                             Controller<double>>);
  constexpr auto limits = Range<double>{-1, 1};
  constexpr auto rates = RateLimiterConfig<double>{2, 3};
  constexpr ControllerConfig<double, OutputRate::slew> cfg{
      .pid = {.kp = 2}, .output_bounds = limits, .output_rate = rates};
  const auto bulk = controller_builder(cfg);
  const auto fluent = controller_builder<double>()
                          .with_pid({.kp = 2})
                          .with_output_bounds(limits)
                          .with_output_rate(rates);
  constexpr auto aw = AntiWindup::partial_integration;
  static_assert(std::same_as<decltype(bulk.build<aw>()),
                             Controller<double, aw, OutputRate::slew>>);
  static_assert(
      std::same_as<decltype(bulk.build<aw>()), decltype(fluent.build<aw>())>);
  ASSERT_TRUE(bulk.validate());
  ASSERT_TRUE(fluent.validate());
  auto a = bulk.build<aw>();
  auto b = fluent.build<aw>();
  a.set_target(1);
  b.set_target(1);
  EXPECT_DOUBLE_EQ(a.update(0, 0.1), 0.2);
  EXPECT_DOUBLE_EQ(b.update(0, 0.1), 0.2);
  EXPECT_FALSE(fluent.with_output_rate({-1, 2}).validate());
}

TEST(Controller, DeducesScalarAndRateFromConstructorConfiguration) {
  constexpr ControllerConfig<double> plain{.pid = {.kp = 2}};
  constexpr ControllerConfig<float, OutputRate::slew> slew{
      .pid = {.kp = 2}, .output_rate = {.rise_rate = 1, .fall_rate = 2}};

  static_assert(std::same_as<decltype(Controller{plain}), Controller<double>>);
  static_assert(
      std::same_as<decltype(Controller{slew}),
                   Controller<float, AntiWindup::none, OutputRate::slew>>);

  Controller direct{slew};
  direct.set_target(1);
  EXPECT_FLOAT_EQ(direct.update(0, 0.5f), 0.5f);
}


template <std::floating_point T, AntiWindup Aw>
void CheckExternalFeedforwardComposition() {
  constexpr PidConfig<T> cfg{.kp = T(1.5),
                             .ki = T(0.5),
                             .kd = T(0.125),
                             .beta = T(0.75),
                             .gamma = T(0.5),
                             .tau_d = T(0.125)};
  pidstack::Pid<T, Aw> pid(cfg);
  pidstack::RateLimiter<T> rate({T(2), T(3)});
  pid.reset();
  rate.reset(T{});

  long double integral = 0;
  long double derivative = 0;
  long double last_target = 0;
  long double last_measurement = 0;
  long double previous = 0;
  for (int k = 0; k < 2048; ++k) {
    const T target = T((k * 17 % 33) - 16) / T(8);
    const T measurement = T((k * 7 % 25) - 12) / T(8);
    const T dt = T(1 + k % 4) / T(16);
    const T ff = T((k * 11 % 21) - 10) / T(8);
    const Range<T> amplitude =
        k % 17 == 0 ? Range<T>{T(0.125), T(0.125)}
                    : Range<T>{T(-1), T(1.5)};
    const auto effective = amplitude.constrain(rate.reachable(dt));
    const Range<T> feedback{effective.lower - ff, effective.upper - ff};
    const T adopted =
        amplitude.clamp(pid.update(target, measurement, dt, feedback) + ff);
    rate.reset(adopted);

    // Independent total-command formulation in extended precision:
    // clamp the reachable endpoints into amplitude, then compute AW on
    // P + I + D + FF rather than shifting the bounds.
    const long double lo =
        std::clamp(previous - 3 * static_cast<long double>(dt),
                   static_cast<long double>(amplitude.lower),
                   static_cast<long double>(amplitude.upper));
    const long double hi =
        std::clamp(previous + 2 * static_cast<long double>(dt),
                   static_cast<long double>(amplitude.lower),
                   static_cast<long double>(amplitude.upper));
    const long double r = target;
    const long double y = measurement;
    const long double period = dt;
    derivative =
        (0.125L * derivative + 0.5L * (r - last_target) -
         (y - last_measurement)) /
        (0.125L + period);
    last_target = r;
    last_measurement = y;
    const long double pd = 1.5L * (0.75L * r - y) + 0.125L * derivative;
    long double increment = 0.5L * (r - y) * period;
    if constexpr (Aw == AntiWindup::partial_integration) {
      const long double before = pd + integral + ff;
      if (increment > 0) {
        increment = before >= hi ? 0 : std::min(increment, hi - before);
      } else if (increment < 0) {
        increment = before <= lo ? 0 : std::max(increment, lo - before);
      }
    }
    integral += increment;
    const long double reference = std::clamp(pd + integral + ff, lo, hi);
    const long double tolerance = std::same_as<T, float> ? 2e-5L : 2e-12L;
    EXPECT_NEAR(static_cast<long double>(adopted), reference, tolerance)
        << "step " << k;
    // The reference adopts its own command, not the implementation output.
    previous = reference;
  }
}

TEST(Controller, ExternalFeedforwardCompositionMatchesTotalCommandOracle) {
  CheckExternalFeedforwardComposition<float, AntiWindup::none>();
  CheckExternalFeedforwardComposition<double, AntiWindup::none>();
  CheckExternalFeedforwardComposition<float, AntiWindup::partial_integration>();
  CheckExternalFeedforwardComposition<double,
                                      AntiWindup::partial_integration>();
}

}  // namespace
