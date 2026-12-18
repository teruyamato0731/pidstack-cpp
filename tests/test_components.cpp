#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <pidstack/pidstack.hpp>
#include <random>
#include <type_traits>

namespace {

template <class T>
class ComponentsTest : public ::testing::Test {
 protected:
  static constexpr long double tolerance =
      128 * static_cast<long double>(std::numeric_limits<T>::epsilon());

  static void Near(T actual, long double expected) {
    ASSERT_TRUE(std::isfinite(actual));
    EXPECT_LE(std::abs(static_cast<long double>(actual) - expected),
              tolerance * std::max(1.0L, std::abs(expected)))
        << "actual=" << actual << " reference=" << expected;
  }
};

using FloatTypes = ::testing::Types<float, double>;
TYPED_TEST_SUITE(ComponentsTest, FloatTypes);

TYPED_TEST(ComponentsTest, RangeValidationAndPriority) {
  using T = TypeParam;
  using R = pidstack::Range<T>;
  const T inf = std::numeric_limits<T>::infinity();
  const T nan = std::numeric_limits<T>::quiet_NaN();
  EXPECT_TRUE(R{}.validate());
  EXPECT_TRUE((R{1, 1}.validate()));
  EXPECT_TRUE((R{-inf, 1}.validate()));
  EXPECT_TRUE((R{1, inf}.validate()));
  EXPECT_FALSE((R{2, 1}.validate()));
  EXPECT_FALSE((R{nan, 1}.validate()));
  EXPECT_FALSE((R{1, nan}.validate()));
  EXPECT_FALSE((R{inf, inf}.validate()));
  EXPECT_FALSE((R{-inf, -inf}.validate()));
  EXPECT_FALSE((R{inf, -inf}.validate()));

  const R a{-1, 1};
  this->Near(a.clamp(-2), -1);
  this->Near(a.clamp(0), 0);
  this->Near(a.clamp(2), 1);
  for (R b : {R{-3, -2}, R{2, 3}, R{0, 2}, R{1, 2}, R{-1, 1}}) {
    const R constrained = a.constrain(b);
    EXPECT_TRUE(constrained.validate());
    EXPECT_GE(constrained.lower, a.lower);
    EXPECT_LE(constrained.upper, a.upper);
    this->Near(constrained.lower, a.clamp(b.lower));
    this->Near(constrained.upper, a.clamp(b.upper));
  }
  const R point{0, 0};
  this->Near(point.clamp(123), 0);
  const auto left = a.constrain(R{-5, -2});
  const auto right = a.constrain(R{2, 5});
  EXPECT_EQ(left.lower, T{-1});
  EXPECT_EQ(left.upper, T{-1});
  EXPECT_EQ(right.lower, T{1});
  EXPECT_EQ(right.upper, T{1});
  // A touching boundary is still a point interval.
  const auto touching = a.constrain(R{1, 3});
  EXPECT_EQ(touching.lower, T{1});
  EXPECT_EQ(touching.upper, T{1});
}

TYPED_TEST(ComponentsTest, RangeUnboundedComposition) {
  using T = TypeParam;
  using R = pidstack::Range<T>;
  const T inf = std::numeric_limits<T>::infinity();
  const auto check = [](R a, R b, R expected) {
    const R result = a.constrain(b);
    EXPECT_TRUE(result.validate());
    EXPECT_EQ(result.lower, expected.lower);
    EXPECT_EQ(result.upper, expected.upper);
  };
  check(R{}, R{}, R{});
  check(R{-1, 1}, R{}, R{-1, 1});
  check(R{}, R{-1, 1}, R{-1, 1});
  check(R{-inf, 1}, R{0, inf}, R{0, 1});
  check(R{0, inf}, R{-inf, 1}, R{0, 1});
  check(R{-inf, 1}, R{-inf, 0}, R{-inf, 0});
  check(R{0, inf}, R{1, inf}, R{1, inf});
  check(R{-inf, -1}, R{1, inf}, R{-1, -1});
  check(R{1, inf}, R{-inf, -1}, R{1, 1});
}

TYPED_TEST(ComponentsTest, LowPassSmallWeightRegression) {
  using T = TypeParam;
  const T small = static_cast<T>(1e-8);
  const T large = static_cast<T>(1e8);
  pidstack::LowPassFilter<T> f({small});
  const long double expected =
      static_cast<long double>(small) * large / (1.0L + small);
  f.reset(large);
  this->Near(f.update(T{0}, T{1}), expected);
  ASSERT_TRUE(f.configure({T{1}}));
  f.reset();
  this->Near(f.update(large, small), expected);
}

TYPED_TEST(ComponentsTest, LowPassConfigurationResetAndTime) {
  using T = TypeParam;
  const T nan = std::numeric_limits<T>::quiet_NaN();
  const T inf = std::numeric_limits<T>::infinity();
  pidstack::LowPassFilter<T> f({T{1}});
  this->Near(f.update(T{1}, T{3}), 0.75L);
  this->Near(f.update(T{1}, T{3}), 0.9375L);
  EXPECT_FALSE(f.configure({T{-1}}));
  EXPECT_FALSE(f.configure({nan}));
  EXPECT_FALSE(f.configure({inf}));
  this->Near(f.config().tau, 1);
  this->Near(f.update(T{1}, T{3}), 0.984375L);
  EXPECT_TRUE(f.configure({T{0}}));
  this->Near(f.update(T{2}, T{1}), 2);
  EXPECT_TRUE(f.configure({T{1}}));
  this->Near(f.update(T{0}, T{1}), 1);
  f.reset(T{4});
  this->Near(f.update(T{0}, std::chrono::seconds(1)), 2);
  f.reset();
  this->Near(f.update(T{1}, T{1}), 0.5L);
  f.reset();
  this->Near(f.update(T{1}, std::chrono::milliseconds(1000)), 0.5L);
  f.reset(T{-2});
  this->Near(f.update(T{2}, T{3}), 1);
  const T max = std::numeric_limits<T>::max();
  f.reset(-max);
  ASSERT_TRUE(f.configure({max}));
  this->Near(f.update(max, max), 0);
}

TYPED_TEST(ComponentsTest, DifferentiatorConfigurationAndTime) {
  using T = TypeParam;
  const T nan = std::numeric_limits<T>::quiet_NaN();
  pidstack::Differentiator<T> d({T{1}});
  this->Near(d.update(T{2}, T{1}), 1);
  this->Near(d.update(T{2}, T{1}), 0.5L);
  EXPECT_FALSE(d.configure({T{-1}}));
  EXPECT_FALSE(d.configure({nan}));
  this->Near(d.config().tau, 1);
  this->Near(d.update(T{2}, T{1}), 0.25L);
  EXPECT_TRUE(d.configure({T{0}}));
  this->Near(d.update(T{4}, T{2}), 1);
  EXPECT_TRUE(d.configure({T{1}}));
  this->Near(d.update(T{4}, T{1}), 0.5L);
  d.reset(T{4}, T{2});
  this->Near(d.update(T{4}, std::chrono::seconds(1)), 1);
  d.reset();
  // Default previous sample is zero; an initial nonzero value differentiates.
  this->Near(d.update(T{2}, T{1}), 1);
  d.reset(T{2});
  this->Near(d.update(T{2}, T{1}), 0);
  d.reset();
  this->Near(d.update(T{1}, std::numeric_limits<T>::min()), 1);
  d.reset();
  this->Near(d.update(T{2}, std::chrono::milliseconds(1000)), 1);
  EXPECT_TRUE(d.configure({T{0}}));
  d.reset(T{0});
  this->Near(d.update(T{2}, T{2}), 1);
  this->Near(d.update(T{2}, T{1}), 0);
  EXPECT_TRUE(d.configure({T{1}}));
  this->Near(d.update(T{3}, T{1}), 0.5L);
}

TYPED_TEST(ComponentsTest, RateLimiterDirectionAndState) {
  using T = TypeParam;
  const T inf = std::numeric_limits<T>::infinity();
  const T nan = std::numeric_limits<T>::quiet_NaN();
  pidstack::RateLimiter<T> r({T{2}, T{1}});
  this->Near(r.update(T{10}, T{1}), 2);
  const auto bounds = r.reachable(T{2});
  this->Near(bounds.lower, 0);
  this->Near(bounds.upper, 6);
  // Query cannot mutate the previous accepted output.
  this->Near(r.update(T{-10}, T{1}), 1);
  this->Near(r.update(T{0}, T{2}), 0);
  EXPECT_FALSE(r.configure({inf, T{1}}));
  EXPECT_FALSE(r.configure({T{1}, nan}));
  EXPECT_FALSE(r.configure({T{-1}, T{1}}));
  this->Near(r.config().rise_rate, 2);
  EXPECT_TRUE(r.configure({T{0}, T{0}}));
  this->Near(r.update(T{10}, T{1}), 0);
  this->Near(r.update(T{-10}, T{1}), 0);
  r.reset(T{-2});
  EXPECT_TRUE(r.configure(pidstack::RateLimiterConfig<T>::symmetric(T{3})));
  this->Near(r.update(T{10}, std::chrono::seconds(1)), 1);
  this->Near(r.update(T{2}, T{1}), 2);  // No overshoot.
  r.reset(T{0});
  this->Near(r.reachable(std::chrono::milliseconds(500)).upper, 1.5L);
  this->Near(r.update(T{3}, T{0.5}), 1.5L);
  EXPECT_TRUE(r.configure({T{0}, T{1}}));
  this->Near(r.update(T{3}, T{1}), 1.5L);
  this->Near(r.update(T{-3}, T{1}), 0.5L);
  r.reset();
  this->Near(r.update(T{10}, T{1}), 0);
}

TYPED_TEST(ComponentsTest, RateLimiterRejectedConfigurationPreservesState) {
  using T = TypeParam;
  using C = pidstack::RateLimiterConfig<T>;
  const T inf = std::numeric_limits<T>::infinity();
  const T nan = std::numeric_limits<T>::quiet_NaN();
  pidstack::RateLimiter<T> r({T{2}, T{1}});
  for (C invalid : {C{inf, 3}, C{3, inf}, C{nan, 3}, C{3, nan}, C{-1, 3},
                    C{3, -1}}) {
    r.reset(T{3});
    ASSERT_EQ(r.update(T{10}, T{1}), T{5});
    EXPECT_FALSE(r.configure(invalid));
    EXPECT_EQ(r.config().rise_rate, T{2});
    EXPECT_EQ(r.config().fall_rate, T{1});
    const auto bounds = r.reachable(T{1});
    EXPECT_EQ(bounds.lower, T{4});
    EXPECT_EQ(bounds.upper, T{7});
    EXPECT_EQ(r.update(T{-10}, T{1}), T{4});
  }
}

TYPED_TEST(ComponentsTest, AmplitudeOverridesDisjointSlewBounds) {
  using T = TypeParam;
  const pidstack::Range<T> amplitude{T{-0.1}, T{0.1}};
  pidstack::RateLimiter<T> limiter({T{0}, T{0}});
  limiter.reset(T{0.5});
  const auto slew = limiter.reachable(T{1});
  const auto admissible = amplitude.constrain(slew);
  this->Near(admissible.lower, 0.1L);
  this->Near(admissible.upper, 0.1L);
  limiter.reset(T{-0.5});
  const auto opposite = amplitude.constrain(limiter.reachable(T{1}));
  this->Near(opposite.lower, -0.1L);
  this->Near(opposite.upper, -0.1L);
}

TYPED_TEST(ComponentsTest, FixedSeedIndependentReference) {
  using T = TypeParam;
  pidstack::LowPassFilter<T> f({T{0.7}});
  pidstack::Differentiator<T> d({T{0.7}});
  pidstack::RateLimiter<T> r({T{2}, T{1}});
  std::mt19937 rng(43);
  std::uniform_real_distribution<double> input(-10, 10);
  std::uniform_real_distribution<double> time(0.05, 2);
  long double y = 0;
  long double q = 0;
  long double previous = 0;
  long double output = 0;
  // Every type runs 10,000 deterministic updates. Independent mathematical
  // expressions use long double and quantized inputs/timestamps.
  for (int step = 0; step < 10000; ++step) {
    const T x = static_cast<T>(input(rng));
    const T dt = static_cast<T>(time(rng));
    const long double h = dt;
    const long double tau = f.config().tau;
    y = (tau * y + h * x) / (tau + h);
    q = (tau * q + static_cast<long double>(x) - previous) / (tau + h);
    previous = x;
    output = std::min(output + 2 * h,
                      std::max(output - h, static_cast<long double>(x)));
    SCOPED_TRACE(step);
    this->Near(f.update(x, dt), y);
    this->Near(d.update(x, dt), q);
    this->Near(r.update(x, dt), output);
  }
}

}  // namespace
