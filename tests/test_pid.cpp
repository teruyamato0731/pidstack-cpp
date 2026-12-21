#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <pidstack/pid.hpp>
#include <random>

namespace {

template <class T>
class PidTest : public ::testing::Test {};

using Types = ::testing::Types<float, double>;
TYPED_TEST_SUITE(PidTest, Types);

TYPED_TEST(PidTest, PositionFormAndSetpointWeights) {
  using T = TypeParam;
  pidstack::Pid<T> pid({.kp = 2, .ki = 1, .kd = 3, .tau_d = 1});
  EXPECT_EQ(pid.update(2, 0, std::chrono::seconds(1)), T{9});
  EXPECT_EQ(pid.update(2, 1, T{1}), T{5});
  ASSERT_TRUE(pid.configure({.kp = 2, .kd = 3, .gamma = 0}));
  pid.reset();
  EXPECT_EQ(pid.update(2, 0, T{1}), T{4});  // PI-D weights.
  ASSERT_TRUE(pid.configure({.kp = 2, .kd = 3, .beta = 0, .gamma = 0}));
  pid.reset();
  EXPECT_EQ(pid.update(2, 0, T{1}), T{0});  // I-PD weights.
  EXPECT_EQ(pid.update(2, 1, T{1}), T{-5});
}

TYPED_TEST(PidTest, IntegralRetuningAndRejectedConfig) {
  using T = TypeParam;
  pidstack::Pid<T> pid({.ki = 2});
  EXPECT_EQ(pid.update(1, 0, T{2}), T{4});
  ASSERT_TRUE(pid.configure({.ki = 3}));
  EXPECT_EQ(pid.update(1, 0, T{1}), T{7});
  EXPECT_FALSE(pid.configure({.ki = 0, .tau_d = -1}));
  EXPECT_FALSE(pid.configure({.kp = std::numeric_limits<T>::infinity()}));
  EXPECT_FALSE(pid.configure({.gamma = std::numeric_limits<T>::quiet_NaN()}));
  EXPECT_EQ(pid.config().ki, T{3});
  EXPECT_EQ(pid.update(1, 0, T{1}), T{10});
  ASSERT_TRUE(pid.configure({}));
  ASSERT_TRUE(pid.configure({.ki = 3}));
  EXPECT_EQ(pid.update(1, 0, T{1}), T{3});
  pid.reset(1, 2);
  EXPECT_EQ(pid.update(1, 0, T{1}), T{3});
}

TYPED_TEST(PidTest, DerivativeHistoryWhileDisabledAndAcrossRetuning) {
  using T = TypeParam;
  pidstack::Pid<T> pid({.tau_d = 1});
  pid.reset(4, 1);
  EXPECT_EQ(pid.update(6, 1, T{1}), T{0});  // q = 1, despite kd = 0.
  ASSERT_TRUE(pid.configure({.kd = 4, .gamma = 0, .tau_d = 1}));
  EXPECT_EQ(pid.update(6, 1, T{1}), T{2});  // No kick when gamma changes.
  ASSERT_TRUE(pid.configure({.kd = 4, .gamma = 0, .tau_d = 0}));
  EXPECT_EQ(pid.update(6, 0, T{2}), T{2});
  ASSERT_TRUE(pid.configure({.kd = 4, .gamma = 0, .tau_d = 1}));
  EXPECT_EQ(pid.update(6, 0, T{1}), T{1});
}

TYPED_TEST(PidTest, PartialIntegrationOnlyUsesAvailableHeadroom) {
  using T = TypeParam;
  using enum pidstack::AntiWindup;
  using R = pidstack::Range<T>;
  pidstack::Pid<T, partial_integration> pid({.ki = 1});
  pidstack::Pid<T, none> unrestricted({.ki = 1});
  const R bounds{-2, 2};
  EXPECT_EQ(pid.update(5, 0, T{1}, bounds), T{2});
  EXPECT_EQ(unrestricted.update(5, 0, T{1}, bounds), T{2});
  EXPECT_EQ(pid.update(0, 0, T{1}), T{2});
  EXPECT_EQ(unrestricted.update(0, 0, T{1}), T{5});
  EXPECT_EQ(pid.update(-6, 0, T{1}, bounds), T{-2});
  EXPECT_EQ(pid.update(0, 0, T{1}), T{-2});
  EXPECT_EQ(pid.update(9, 0, T{1}, R{1, 1}), T{1});
  EXPECT_EQ(pid.update(0, 0, T{1}), T{1});
  pid.reset();
  EXPECT_EQ(pid.update(5, 0, T{1}), T{5});
  EXPECT_EQ(pid.update(1, 0, T{1}, bounds), T{2});
  EXPECT_EQ(pid.update(-1, 0, T{1}, bounds), T{2});
  EXPECT_EQ(pid.update(0, 0, T{1}), T{4});  // Only the natural inward step.
}

TYPED_TEST(PidTest, PartialIntegrationAccountsForProportionalAndDerivative) {
  using T = TypeParam;
  pidstack::Pid<T, pidstack::AntiWindup::partial_integration> pid(
      {.kp = 1, .ki = 1, .kd = 1});
  EXPECT_EQ(pid.update(2, 0, T{1}, {-5, 5}), T{5});  // p+d = 4; I gets 1.
  ASSERT_TRUE(pid.configure({.ki = 1}));
  EXPECT_EQ(pid.update(0, 0, T{1}), T{1});
}

TYPED_TEST(PidTest, IndependentReferenceAtVariableTimeSteps) {
  using T = TypeParam;
  pidstack::Pid<T, pidstack::AntiWindup::partial_integration> pid(
      {.kp = T{0.75},
       .ki = T{0.5},
       .kd = T{0.25},
       .beta = T{0.5},
       .gamma = T{0.25},
       .tau_d = T{0.5}});
  std::mt19937 rng(531);
  long double integral = 0, derivative = 0, previous_r = 0, previous_y = 0;
  for (int i = 0; i < 10000; ++i) {
    const int r = static_cast<int>(rng() % 17) - 8;
    const int y = static_cast<int>(rng() % 17) - 8;
    const T dt = static_cast<T>(1 + rng() % 8) / 8;
    const long double low = -2 - static_cast<int>(rng() % 4);
    const long double high = 2 + static_cast<int>(rng() % 4);
    derivative =
        (0.5L * derivative + 0.25L * (r - previous_r) - (y - previous_y)) /
        (0.5L + dt);
    previous_r = r;
    previous_y = y;
    const long double pd = 0.75L * (0.5L * r - y) + 0.25L * derivative;
    const long double before = pd + integral;
    const long double trial = before + 0.5L * (r - y) * dt;
    // Project the candidate onto the admissible output interval extended to
    // include the previous total. This neither forces nor worsens saturation.
    integral +=
        std::clamp(trial, std::min(low, before), std::max(high, before)) -
        before;
    const long double expected = std::clamp(pd + integral, low, high);
    const T actual = pid.update(static_cast<T>(r), static_cast<T>(y), dt,
                                {static_cast<T>(low), static_cast<T>(high)});
    SCOPED_TRACE(i);
    EXPECT_NEAR(actual, expected, 256 * std::numeric_limits<T>::epsilon());
  }
}
}  // namespace
