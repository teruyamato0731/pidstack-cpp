#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <pidstack/trapezoidal_profiler.hpp>
#include <random>
#include <type_traits>

namespace {

template <class T>
class ProfilerTest : public ::testing::Test {
 protected:
  static constexpr long double tolerance =
      512 * static_cast<long double>(std::numeric_limits<T>::epsilon());

  static void Near(T actual, long double expected) {
    ASSERT_TRUE(std::isfinite(actual));
    EXPECT_LE(std::abs(static_cast<long double>(actual) - expected),
              tolerance * std::max(1.0L, std::abs(expected)));
  }

  static void Check(pidstack::ProfileReference<T> actual, long double position,
                    long double velocity, long double acceleration) {
    Near(actual.position, position);
    Near(actual.velocity, velocity);
    Near(actual.acceleration, acceleration);
  }
};

using Types = ::testing::Types<float, double>;
TYPED_TEST_SUITE(ProfilerTest, Types);

TYPED_TEST(ProfilerTest, TrapezoidAndBoundaryAcceleration) {
  using T = TypeParam;
  pidstack::TrapezoidalProfiler profiler{
      pidstack::TrapezoidalProfilerConfig<T>{1, 1}};
  static_assert(
      std::same_as<decltype(profiler), pidstack::TrapezoidalProfiler<T>>);
  this->Check(profiler.update(T{2}, T{0.5}), 0.125, 0.5, 1);
  this->Check(profiler.update(T{2}, T{0.5}), 0.5, 1, 0);
  this->Check(profiler.update(T{2}, T{0.5}), 1, 1, 0);
  this->Check(profiler.update(T{2}, T{0.5}), 1.5, 1, -1);
  this->Check(profiler.update(T{2}, T{0.5}), 1.875, 0.5, -1);
  const auto done = profiler.update(T{2}, T{0.5});
  EXPECT_EQ(done.position, T{2});
  EXPECT_EQ(done.velocity, T{0});
  EXPECT_EQ(done.acceleration, T{0});
  this->Check(profiler.update(T{2}, T{100}), 2, 0, 0);
}

TYPED_TEST(ProfilerTest, TriangularNegativeAndLargeStep) {
  using T = TypeParam;
  pidstack::TrapezoidalProfiler<T> profiler({2, 1});
  this->Check(profiler.update(T{-1}, std::chrono::milliseconds(500)), -0.125,
              -0.5, -1);
  this->Check(profiler.update(T{-1}, T{0.5}), -0.5, -1, 1);
  this->Check(profiler.update(T{-1}, T{10}), -1, 0, 0);
  profiler.reset(T{2});
  this->Check(profiler.update(T{2}, T{1}), 2, 0, 0);
}

TYPED_TEST(ProfilerTest, NonzeroVelocityAndInfeasibleCloserGoal) {
  using T = TypeParam;
  pidstack::TrapezoidalProfiler<T> profiler({2, 1});
  // The stopping displacement at 1 m/s is 0.5 m.
  profiler.reset(T{0}, T{1});
  this->Check(profiler.update(T{0.5}, T{0.25}), 0.21875, 0.75, -1);
  this->Check(profiler.update(T{0.5}, T{0.75}), 0.5, 0, 0);
  profiler.reset(T{0}, T{1});
  const auto past = profiler.update(T{0.125}, T{1});
  this->Check(past, 0.5, 0, -1);
  const auto reversed = profiler.update(T{0.125}, T{0.25});
  this->Check(reversed, 0.46875, -0.25, -1);
  this->Check(profiler.update(T{0.125}, T{4}), 0.125, 0, 0);

  profiler.reset(T{0}, T{-1});
  this->Check(profiler.update(T{1}, T{0.5}), -0.375, -0.5, 1);
  this->Check(profiler.update(T{1}, T{5}), 1, 0, 0);
}

TYPED_TEST(ProfilerTest, RetargetAndRetuneWithoutVelocityJump) {
  using T = TypeParam;
  pidstack::TrapezoidalProfiler<T> profiler({1, 1});
  this->Check(profiler.update(T{3}, T{1}), 0.5, 1, 0);
  const auto before = profiler.reference();
  EXPECT_FALSE(profiler.configure({T{0.5}, T{1}}));
  EXPECT_EQ(profiler.config().max_velocity, T{1});
  this->Check(profiler.reference(), before.position, before.velocity,
              before.acceleration);
  const auto changed = profiler.update(T{-1}, T{0.25});
  this->Check(changed, 0.71875, 0.75, -1);
  EXPECT_TRUE(profiler.configure({T{2}, T{2}}));
  const auto retuned = profiler.update(T{-1}, T{0.125});
  this->Near(retuned.velocity, 0.5);
  this->Near(retuned.position, 0.796875);
  this->Check(profiler.update(T{-1}, T{5}), -1, 0, 0);
}

TYPED_TEST(ProfilerTest, InvalidConfiguration) {
  using T = TypeParam;
  using Profiler = pidstack::TrapezoidalProfiler<T>;
  const T nan = std::numeric_limits<T>::quiet_NaN();
  const T inf = std::numeric_limits<T>::infinity();
  EXPECT_TRUE(Profiler::validate({T{1}, T{1}}));
  EXPECT_FALSE(Profiler::validate({T{0}, T{1}}));
  EXPECT_FALSE(Profiler::validate({T{1}, T{0}}));
  EXPECT_FALSE(Profiler::validate({T{-1}, T{1}}));
  EXPECT_FALSE(Profiler::validate({T{1}, T{-1}}));
  EXPECT_FALSE(Profiler::validate({nan, T{1}}));
  EXPECT_FALSE(Profiler::validate({T{1}, inf}));
  Profiler profiler({1, 1});
  const auto state = profiler.update(T{2}, T{0.5});
  EXPECT_FALSE(profiler.configure({nan, T{1}}));
  this->Check(profiler.reference(), state.position, state.velocity,
              state.acceleration);
  this->Check(profiler.update(T{2}, T{0.5}), 0.5, 1, 0);
}

// Independent long-double phase reference. Solve the displacement equation
// by bisection on peak speed, then integrate each constant-acceleration phase.
struct ReferencePlan {
  long double sign, a, u, peak, t1, t2, t3, origin, goal;

  static auto Make(long double x, long double v, long double goal,
                            long double limit, long double a) -> ReferencePlan {
    const long double brake = std::copysign(v * v / (2 * a), v);
    const long double d = goal - x;
    const long double sign = (d < brake || (d == brake && v < 0)) ? -1 : 1;
    const long double u = sign * v;
    const long double distance = sign * d;
    const auto required = [=](long double p) {
      return ((p - u) * (p + u) + p * p) / (2 * a);
    };
    long double low = std::max(0.0L, u);
    long double high = limit;
    if (required(limit) > distance) {
      for (int i = 0; i != 80; ++i) {
        const auto mid = (low + high) / 2;
        if (required(mid) < distance)
          low = mid;
        else
          high = mid;
      }
    }
    const long double peak = high;
    const long double cruise =
        peak > 0 ? std::max(0.0L, (distance - required(peak)) / peak) : 0;
    return {sign, a, u, peak, (peak - u) / a, cruise, peak / a, x, goal};
  }

  auto At(long double t) const -> pidstack::ProfileReference<long double> {
    if (t >= t1 + t2 + t3) return {goal, 0, 0};
    const long double first = std::min(t, t1);
    long double x = u * first + a * first * first / 2;
    long double v = u + a * first;
    if (t < t1) return {origin + sign * x, sign * v, sign * a};
    const long double second = std::min(t - first, t2);
    x += peak * second;
    if (t < t1 + t2) return {origin + sign * x, sign * peak, 0};
    const long double third = t - first - second;
    x += peak * third - a * third * third / 2;
    v = peak - a * third;
    return {origin + sign * x, sign * v, -sign * a};
  }
};

TYPED_TEST(ProfilerTest, LongProfileAccumulatesSmallTimeSteps) {
  using T = TypeParam;
  const T dt = T{0.001};
  pidstack::TrapezoidalProfiler<T> profiler({T{3}, T{2}});
  constexpr T goal = T{1000};
  const long double end_time = 1000.0L / 3.0L + 1.5L;
  const int expected_steps =
      static_cast<int>(std::ceil(end_time / static_cast<long double>(dt)));
  int steps = 0;
  for (; steps < expected_steps + 2; ++steps) {
    const auto ref = profiler.update(goal, dt);
    if (steps == 99999) {
      const auto elapsed = 100000.0L * static_cast<long double>(dt);
      this->Near(ref.position, 3.0L * (elapsed - 0.75L));
      EXPECT_EQ(ref.velocity, T{3});
    }
    if (ref.position == goal && ref.velocity == T{}) break;
  }
  EXPECT_LE(std::abs(steps + 1 - expected_steps), 1);
  this->Check(profiler.reference(), goal, 0, 0);

  // Reset must discard both the plan and its time compensation.
  profiler.reset();
  this->Check(profiler.update(T{1}, T{0.5}), 0.25, 1, 2);
}

TYPED_TEST(ProfilerTest, RandomFiniteTimeReferenceAndVariableSteps) {
  using T = TypeParam;
  std::mt19937 rng(20261223);
  std::uniform_real_distribution<double> pos(-5, 5);
  std::uniform_real_distribution<double> limits(0.25, 3);
  std::uniform_real_distribution<double> normalized(-1, 1);
  std::uniform_real_distribution<double> duration(0.01, 0.4);
  for (int i = 0; i != 1000; ++i) {
    const T x = static_cast<T>(pos(rng));
    const T goal = static_cast<T>(pos(rng));
    const T limit = static_cast<T>(limits(rng));
    const T a = static_cast<T>(limits(rng));
    const T v = static_cast<T>(normalized(rng)) * limit;
    pidstack::TrapezoidalProfiler<T> profiler({limit, a});
    profiler.reset(x, v);
    const auto plan = ReferencePlan::Make(x, v, goal, limit, a);
    T elapsed{};
    T previous = v;
    for (int step = 0; step != 12; ++step) {
      const T dt = static_cast<T>(duration(rng));
      elapsed += dt;
      const auto sample = profiler.update(goal, dt);
      const auto expected = plan.At(elapsed);
      this->Near(sample.position, expected.position);
      this->Near(sample.velocity, expected.velocity);
      EXPECT_LE(std::abs(sample.velocity), limit);
      EXPECT_LE(std::abs(static_cast<long double>(sample.velocity) - previous),
                static_cast<long double>(a) * dt + this->tolerance * 10);
      previous = sample.velocity;
    }
    const auto done = profiler.update(goal, T{100});
    EXPECT_EQ(done.position, goal);
    EXPECT_EQ(done.velocity, T{0});
    EXPECT_EQ(done.acceleration, T{0});
  }
}

}  // namespace
