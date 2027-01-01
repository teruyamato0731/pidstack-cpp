#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <limits>
#include <type_traits>
#include <utility>

#include "pidstack/controller.hpp"
#include "pidstack/trapezoidal_profiler.hpp"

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
  static_assert(std::same_as<decltype(bulk.with_anti_windup<aw>().build()),
                             Controller<double, aw, OutputRate::slew>>);
  static_assert(std::same_as<decltype(bulk.with_anti_windup<aw>().build()),
                             decltype(fluent.with_anti_windup<aw>().build())>);
  ASSERT_TRUE(bulk.validate());
  ASSERT_TRUE(fluent.validate());
  auto a = bulk.with_anti_windup<aw>().build();
  auto b = fluent.with_anti_windup<aw>().build();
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

struct StatefulFeedforward {
  double gain = 2;
  double last_target = 0;
  double elapsed = 0;
  int calls = 0;

  auto operator()(double target, double dt) noexcept -> double {
    ++calls;
    last_target = target;
    elapsed += dt;
    return gain * target;
  }
};

template <class C>
concept HasFeedforward = requires(C c) { c.feedforward(); };

static_assert(!HasFeedforward<Controller<double>>);

TEST(Controller, FeedforwardOwnsStateAndUsesTargetAndSeconds) {
  const StatefulFeedforward original{};
  Controller controller{ControllerConfig<double>{.pid = {.kp = 1}}, original};
  static_assert(
      std::same_as<decltype(controller),
                   Controller<double, AntiWindup::none, OutputRate::none,
                              StatefulFeedforward>>);
  static_assert(std::same_as<decltype(std::as_const(controller).feedforward()),
                             const StatefulFeedforward&>);
  controller.set_target(3);
  EXPECT_DOUBLE_EQ(controller.update(1, std::chrono::milliseconds{250}), 8);
  EXPECT_EQ(controller.feedforward().calls, 1);
  EXPECT_DOUBLE_EQ(controller.feedforward().last_target, 3);
  EXPECT_DOUBLE_EQ(controller.feedforward().elapsed, 0.25);
  EXPECT_EQ(original.calls, 0);

  controller.feedforward().gain = -1;
  EXPECT_DOUBLE_EQ(controller.update(1, 0.5), -1);
  EXPECT_EQ(controller.feedforward().calls, 2);
  EXPECT_DOUBLE_EQ(controller.feedforward().elapsed, 0.75);

  auto config = controller.config();
  config.pid.kp = 2;
  ASSERT_TRUE(controller.configure(config));
  controller.reset(3, 1);
  EXPECT_EQ(controller.feedforward().calls, 2);
  EXPECT_DOUBLE_EQ(controller.update(1, 0.125), 1);
  EXPECT_EQ(controller.feedforward().calls, 3);
}

auto VelocityFeedforward(double target, double dt) noexcept -> double {
  return target * dt;
}

TEST(Controller, FeedforwardBuilderAndFunctionPointer) {
  constexpr auto config = ControllerConfig<float, OutputRate::slew>{
      .output_bounds = {-5, 5}, .output_rate = {1, 2}};
  auto ff = [gain = 2.0f](float target, float dt) noexcept {
    return gain * target * dt;
  };
  auto controller = controller_builder(config)
                        .with_anti_windup<AntiWindup::partial_integration>()
                        .with_feedforward(ff)
                        .build();
  static_assert(std::same_as<decltype(controller),
                             Controller<float, AntiWindup::partial_integration,
                                        OutputRate::slew, decltype(ff)>>);
  controller.set_target(4);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), 0.5f);
  controller.set_target(-4);
  EXPECT_FLOAT_EQ(controller.update(0, 0.5f), -0.5f);

  Controller function{ControllerConfig<double>{}, VelocityFeedforward};
  function.set_target(4);
  EXPECT_DOUBLE_EQ(function.update(0, 0.25), 1);
}

struct MoveOnlyFeedforward {
  explicit MoveOnlyFeedforward(double value) noexcept : value(value) {}
  MoveOnlyFeedforward(MoveOnlyFeedforward&&) noexcept = default;
  MoveOnlyFeedforward(const MoveOnlyFeedforward&) = delete;
  auto operator()(double, double) noexcept -> double { return value; }
  double value;
};

TEST(Controller, SupportsMoveOnlyFeedforwardWithoutDefaultConstruction) {
  auto controller = controller_builder<double>()
                        .with_feedforward(MoveOnlyFeedforward{3})
                        .build();
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 3);
  controller.feedforward().value = 5;
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 5);
}

template <class F>
concept CanBuildFeedforward = requires(F f) {
  controller_builder<double>().with_feedforward(std::move(f)).build();
};

static_assert(
    !CanBuildFeedforward<decltype([](double) noexcept { return 0; })>);
static_assert(!CanBuildFeedforward<decltype([](double, double) { return 0; })>);
static_assert(
    CanBuildFeedforward<decltype([](double, double) noexcept { return 0.0; })>);

TEST(Controller, FeedforwardConsumesIntegralHeadroomAndCanRelieveSaturation) {
  // Integral + FF is limited to [−3, 3]. Resetting PID does not reset the
  // callable, so use the accessor with an explicitly mutable state.
  struct Constant {
    double value;
    auto operator()(double, double) const noexcept -> double { return value; }
  };
  auto controller = controller_builder<double>()
                        .with_pid({.ki = 1})
                        .with_output_bounds({-3, 3})
                        .with_anti_windup<AntiWindup::partial_integration>()
                        .with_feedforward(Constant{2})
                        .build();
  controller.set_target(2);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 3);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 3);
  controller.feedforward().value = 0;
  controller.set_target(0);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 1);
  controller.feedforward().value = 4;
  controller.set_target(-2);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 3);
  controller.feedforward().value = 0;
  controller.set_target(0);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), -1);
}

TEST(Controller, LargeFeedforwardDoesNotCollapseNarrowBounds) {
  const auto ff = [](double target, double) noexcept { return target; };
  auto controller = controller_builder<double>()
                        .with_pid({.ki = 1})
                        .with_output_bounds({-1, 1})
                        .with_anti_windup<AntiWindup::partial_integration>()
                        .with_feedforward(ff)
                        .build();
  controller.set_target(1e20);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 1);
  controller.set_target(-1e20);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), -1);
  controller.set_target(0);
  EXPECT_DOUBLE_EQ(controller.update(0, 1), 0);
}

template <std::floating_point T, AntiWindup Aw, OutputRate Rate,
          bool Integrated>
void CheckFeedforwardComposition() {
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

  struct Feedforward {
    T value{};
    auto operator()(T, T) noexcept -> T { return value; }
  };
  ControllerConfig<T, Rate> config{.pid = cfg};
  if constexpr (Rate == OutputRate::slew) config.output_rate = {T(2), T(3)};
  auto controller = controller_builder(config)
                        .template with_anti_windup<Aw>()
                        .with_feedforward(Feedforward{})
                        .build();
  controller.reset();
  auto diagnostic = controller;
  using Bits = std::array<std::byte, sizeof(T)>;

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
        k % 17 == 0 ? Range<T>{T(0.125), T(0.125)} : Range<T>{T(-1), T(1.5)};
    T adopted;
    pidstack::ControlTerms<T> terms;
    if constexpr (Integrated) {
      config.output_bounds = amplitude;
      ASSERT_TRUE(controller.configure(config));
      controller.feedforward().value = ff;
      controller.set_target(target);
      adopted = controller.update(measurement, dt);
      ASSERT_TRUE(diagnostic.configure(config));
      diagnostic.feedforward().value = ff;
      diagnostic.set_target(target);
      terms = diagnostic.update_with_terms(measurement, dt);
      EXPECT_EQ(std::bit_cast<Bits>(terms.output),
                std::bit_cast<Bits>(adopted));
    } else {
      const auto effective = amplitude.constrain(rate.reachable(dt));
      const Range<T> feedback{effective.lower - ff, effective.upper - ff};
      adopted =
          amplitude.clamp(pid.update(target, measurement, dt, feedback) + ff);
      rate.reset(adopted);
    }

    // Independent total-command formulation in extended precision:
    // clamp the reachable endpoints into amplitude, then compute AW on
    // P + I + D + FF rather than shifting the bounds.
    long double lo = amplitude.lower;
    long double hi = amplitude.upper;
    if constexpr (Rate == OutputRate::slew) {
      lo = std::clamp(previous - 3 * static_cast<long double>(dt), lo, hi);
      hi = std::clamp(previous + 2 * static_cast<long double>(dt),
                      static_cast<long double>(amplitude.lower),
                      static_cast<long double>(amplitude.upper));
    }
    const long double r = target;
    const long double y = measurement;
    const long double period = dt;
    derivative = (0.125L * derivative + 0.5L * (r - last_target) -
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
    if constexpr (Integrated) {
      EXPECT_NEAR(terms.proportional, 1.5L * (0.75L * r - y), tolerance);
      EXPECT_NEAR(terms.derivative, 0.125L * derivative, tolerance);
      EXPECT_NEAR(terms.integral, integral, tolerance);
      ASSERT_TRUE(terms.feedforward.has_value());
      EXPECT_EQ(*terms.feedforward, ff);
      EXPECT_NEAR(terms.unclamped_output, pd + integral + ff, tolerance);
      EXPECT_NEAR(terms.effective_bounds.lower, lo, tolerance);
      EXPECT_NEAR(terms.effective_bounds.upper, hi, tolerance);
    }
    // The reference adopts its own command, not the implementation output.
    previous = reference;
  }
}

TEST(Controller, ExternalFeedforwardCompositionMatchesTotalCommandOracle) {
  CheckFeedforwardComposition<float, AntiWindup::none, OutputRate::slew,
                              false>();
  CheckFeedforwardComposition<double, AntiWindup::none, OutputRate::slew,
                              false>();
  CheckFeedforwardComposition<float, AntiWindup::partial_integration,
                              OutputRate::slew, false>();
  CheckFeedforwardComposition<double, AntiWindup::partial_integration,
                              OutputRate::slew, false>();
}

TEST(Controller, IntegratedFeedforwardMatchesTotalCommandOracle) {
  CheckFeedforwardComposition<float, AntiWindup::none, OutputRate::none,
                              true>();
  CheckFeedforwardComposition<double, AntiWindup::none, OutputRate::none,
                              true>();
  CheckFeedforwardComposition<float, AntiWindup::partial_integration,
                              OutputRate::none, true>();
  CheckFeedforwardComposition<double, AntiWindup::partial_integration,
                              OutputRate::none, true>();
  CheckFeedforwardComposition<float, AntiWindup::none, OutputRate::slew,
                              true>();
  CheckFeedforwardComposition<double, AntiWindup::none, OutputRate::slew,
                              true>();
  CheckFeedforwardComposition<float, AntiWindup::partial_integration,
                              OutputRate::slew, true>();
  CheckFeedforwardComposition<double, AntiWindup::partial_integration,
                              OutputRate::slew, true>();
}

template <std::floating_point T>
struct ProfileFeedforward {
  pidstack::ProfileReference<T> ref{};
  int calls{};
  int resets{};
  T target{};
  T period{};

  void reset(const pidstack::ProfileReference<T>& value) noexcept {
    ++resets;
    ref = value;
  }

  auto operator()(const pidstack::ProfileReference<T>& value, T dt) noexcept
      -> T {
    ++calls;
    ref = value;
    target = value.position;
    period = dt;
    return T(0.5) * ref.velocity + T(0.125) * ref.acceleration;
  }
};

template <class C>
concept HasProfiler = requires(C c) { c.profiler(); };

static_assert(!HasProfiler<Controller<double>>);

TEST(Controller, DeducesProfilerAndSupportsArbitraryFeedforward) {
  using pidstack::TrapezoidalProfiler;
  using pidstack::TrapezoidalProfilerConfig;
  constexpr auto cfg = ControllerConfig<double>{.pid = {.kp = 2}};
  const auto profile = TrapezoidalProfiler{TrapezoidalProfilerConfig<double>{}};
  Controller plain{cfg, profile};
  Controller with_ff{cfg, ProfileFeedforward<double>{}, profile};
  static_assert(HasProfiler<decltype(plain)>);
  static_assert(!HasFeedforward<decltype(plain)>);
  static_assert(std::same_as<decltype(std::as_const(plain).profiler()),
                             const TrapezoidalProfiler<double>&>);
  static_assert(
      std::same_as<
          decltype(controller_builder(cfg).with_profiler(profile).build()),
          decltype(plain)>);
  static_assert(
      std::same_as<decltype(controller_builder(cfg)
                                .with_feedforward(ProfileFeedforward<double>{})
                                .with_profiler(profile)
                                .build()),
                   decltype(with_ff)>);

  plain.reset(2.0, 1.0);
  EXPECT_DOUBLE_EQ(plain.profiler().reference().position, 1.0);
  EXPECT_DOUBLE_EQ(plain.update(1.0, 0.5), 0.25);

  with_ff.reset(2.0, 1.0, 0.0, 0.5);
  EXPECT_DOUBLE_EQ(with_ff.profiler().reference().velocity, 0.5);
  EXPECT_DOUBLE_EQ(with_ff.feedforward().ref.velocity, 0.5);
  EXPECT_EQ(with_ff.feedforward().resets, 1);
  EXPECT_EQ(with_ff.feedforward().calls, 0);
  with_ff.update(1.0, std::chrono::milliseconds{250});
  EXPECT_DOUBLE_EQ(with_ff.feedforward().target,
                   with_ff.profiler().reference().position);
  EXPECT_DOUBLE_EQ(with_ff.feedforward().period, 0.25);
  EXPECT_EQ(with_ff.feedforward().calls, 1);
  with_ff.reset(1.0, 1.0);
  EXPECT_EQ(with_ff.feedforward().resets, 2);
  EXPECT_DOUBLE_EQ(with_ff.feedforward().ref.velocity, 0.0);

  // A by-value callable can consume the complete generated reference.
  auto position_ff = [](pidstack::ProfileReference<double> ref,
                        double dt) noexcept { return ref.position * dt; };
  Controller value_ff{ControllerConfig<double>{}, position_ff, profile};
  value_ff.reset(2.0, 0.0);
  EXPECT_DOUBLE_EQ(value_ff.update(0.0, 0.5), 0.0625);
  static_assert(std::same_as<decltype(value_ff)::reference_type,
                             pidstack::ProfileReference<double>>);
  static_assert(std::same_as<Controller<double>::reference_type, double>);
}

struct ThrowingReset {
  auto operator()(double, double) noexcept -> double { return 0; }
  void reset() {}
};

struct ThrowingReferenceReset {
  auto operator()(const pidstack::ProfileReference<double>&, double) noexcept
      -> double {
    return 0;
  }
  void reset(const pidstack::ProfileReference<double>&) {}
  void reset() noexcept {}
};

struct CustomReference {
  double position;
  double effort;
};

struct CustomProfiler {
  using reference_type = CustomReference;
  CustomReference ref{};
  int steps{};
  auto update(double goal, double) noexcept -> reference_type {
    ++steps;
    ref = {goal, 3.0};
    return ref;
  }
  auto reference() const noexcept -> reference_type { return ref; }
  void reset(double position, double velocity) noexcept {
    ref = {position, velocity};
    steps = 0;
  }
};

struct BorrowedProfiler {
  using reference_type = CustomReference&;
  CustomReference ref{};
  auto update(double, double) noexcept -> reference_type { return ref; }
  auto reference() const noexcept -> reference_type;
  void reset(double, double) noexcept {}
};

struct CustomFF {
  CustomReference initial{};
  int reset_calls{};
  int fallback_calls{};
  auto operator()(const CustomReference& r, double) noexcept -> double {
    return r.effort;
  }
  void reset(const CustomReference& r) noexcept {
    initial = r;
    ++reset_calls;
  }
  void reset() noexcept { ++fallback_calls; }
};

TEST(Controller, CustomProfilerReferenceAndTypedReset) {
  auto c = controller_builder<double>()
               .with_pid({.kp = 2.0})
               .with_feedforward(CustomFF{})
               .with_profiler(CustomProfiler{})
               .build();
  static_assert(std::same_as<decltype(c)::reference_type, CustomReference>);
  c.reset(1.0, 0.5, 0.0, 0.25);
  EXPECT_EQ(c.feedforward().initial.position, 0.5);
  EXPECT_EQ(c.feedforward().initial.effort, 0.25);
  EXPECT_EQ(c.feedforward().reset_calls, 1);
  EXPECT_EQ(c.feedforward().fallback_calls, 0);
  EXPECT_EQ(c.update(0.5, 0.1), 4.0);
  EXPECT_EQ(c.profiler().steps, 1);
  EXPECT_EQ(c.update(0.5, 0.1), 4.0);
  EXPECT_EQ(c.profiler().steps, 2);
}

// A named builder preserves selected component types regardless of order.
TEST(Controller, NamedBuilderCompositionOrderAndReusableLvalue) {
  constexpr auto aw = AntiWindup::partial_integration;
  const auto profile_first = controller_builder<double>()
                                 .with_profiler(CustomProfiler{})
                                 .with_feedforward(CustomFF{})
                                 .with_anti_windup<aw>()
                                 .with_output_rate({2, 3})
                                 .with_pid({.kp = 2})
                                 .with_output_bounds({-3, 3});
  const auto ff_first = controller_builder<double>()
                            .with_feedforward(CustomFF{})
                            .with_pid({.kp = 2})
                            .with_output_bounds({-3, 3})
                            .with_output_rate({2, 3})
                            .with_anti_windup<aw>()
                            .with_profiler(CustomProfiler{});
  static_assert(std::same_as<decltype(profile_first.build()),
                             decltype(ff_first.build())>);
  static_assert(
      std::same_as<
          decltype(profile_first.build()),
          Controller<double, aw, OutputRate::slew, CustomFF, CustomProfiler>>);
  auto first = profile_first.build();
  auto second = ff_first.build();
  auto independent = profile_first.with_pid({.kp = 4}).build();
  EXPECT_EQ(first.config().pid.kp, 2);
  EXPECT_EQ(independent.config().pid.kp, 4);
  first.reset(1, 0.5);
  second.reset(1, 0.5);
  for (int i = 0; i < 8; ++i) {
    EXPECT_EQ(first.update(0.5, 0.25), second.update(0.5, 0.25));
  }
  EXPECT_EQ(first.profiler().steps, 8);
  EXPECT_EQ(profile_first.build().profiler().steps, 0);
}

struct MoveOnlyProfiler : CustomProfiler {
  explicit MoveOnlyProfiler(double position) noexcept {
    ref.position = position;
  }
  MoveOnlyProfiler(MoveOnlyProfiler&&) noexcept = default;
  MoveOnlyProfiler(const MoveOnlyProfiler&) = delete;
};

struct MoveOnlyProfileFF {
  explicit MoveOnlyProfileFF(double gain) noexcept : gain(gain) {}
  MoveOnlyProfileFF(MoveOnlyProfileFF&&) noexcept = default;
  MoveOnlyProfileFF(const MoveOnlyProfileFF&) = delete;
  auto operator()(const CustomReference& ref, double) noexcept -> double {
    return gain * ref.effort;
  }
  double gain;
};

template <class B>
concept CanBuildFromLvalue = requires(B& b) { b.build(); };

TEST(Controller, NamedBuilderOwnsMoveOnlyComponents) {
  auto b = controller_builder<double>()
               .with_feedforward(MoveOnlyProfileFF{2})
               .with_profiler(MoveOnlyProfiler{0.5})
               .with_anti_windup<AntiWindup::partial_integration>()
               .with_output_rate({10, 10})
               .with_pid({.kp = 1})
               .with_output_bounds({-10, 10});
  static_assert(!CanBuildFromLvalue<decltype(b)>);
  ASSERT_TRUE(b.validate());
  auto c = std::move(b).build();
  EXPECT_EQ(c.profiler().reference().position, 0.5);
  c.reset(1, 0.5);
  EXPECT_EQ(c.update(0.5, 1), 6.5);
}

template <class F, class P>
concept CanBuildProfiled = requires(F f, P p) {
  controller_builder<double>()
      .with_feedforward(std::move(f))
      .with_profiler(std::move(p))
      .build();
};

static_assert(!CanBuildFeedforward<ThrowingReset>);
static_assert(!CanBuildProfiled<ThrowingReferenceReset,
                                pidstack::TrapezoidalProfiler<double>>);
static_assert(!CanBuildProfiled<ProfileFeedforward<double>,
                                pidstack::TrapezoidalProfiler<float>>);
static_assert(!CanBuildProfiled<decltype(&VelocityFeedforward),
                                pidstack::TrapezoidalProfiler<double>>);
static_assert(!CanBuildFeedforward<ProfileFeedforward<double>>);
static_assert(CanBuildProfiled<CustomFF, CustomProfiler>);
static_assert(!CanBuildProfiled<CustomFF, BorrowedProfiler>);

template <std::floating_point T, AntiWindup Aw, OutputRate Rate, bool HasFF>
void CheckProfileComposition() {
  using pidstack::TrapezoidalProfiler;
  using pidstack::TrapezoidalProfilerConfig;
  const auto profile = TrapezoidalProfiler{TrapezoidalProfilerConfig<T>{
      .max_velocity = T(2), .max_acceleration = T(3)}};
  ControllerConfig<T, Rate> config{.pid = {.kp = T(2),
                                           .ki = T(0.5),
                                           .kd = T(0.125),
                                           .beta = T(0.75),
                                           .gamma = T(0.5),
                                           .tau_d = T(0.25)},
                                   .output_bounds = {T(-1), T(1.5)}};
  if constexpr (Rate == OutputRate::slew) config.output_rate = {T(2), T(3)};
  pidstack::ProfileReference<T> manual_ref{};
  auto manual = [&] {
    if constexpr (HasFF) {
      return controller_builder(config)
          .template with_anti_windup<Aw>()
          .with_feedforward([&manual_ref](T, T) noexcept {
            return T(0.5) * manual_ref.velocity +
                   T(0.125) * manual_ref.acceleration;
          })
          .build();
    } else {
      return controller_builder(config).template with_anti_windup<Aw>().build();
    }
  }();
  auto integrated = [&] {
    if constexpr (HasFF) {
      return controller_builder(config)
          .template with_anti_windup<Aw>()
          .with_profiler(profile)
          .with_feedforward(ProfileFeedforward<T>{})
          .build();
    } else {
      return controller_builder(config)
          .template with_anti_windup<Aw>()
          .with_profiler(profile)
          .build();
    }
  }();
  auto diagnostic = integrated;
  using Bits = std::array<std::byte, sizeof(T)>;
  auto external_profile = profile;
  const T initial_position = T(0.5);
  const T initial_velocity = T(0.25);
  external_profile.reset(initial_position, initial_velocity);
  manual.reset(initial_position, initial_position);
  integrated.reset(T(1), initial_position, T{}, initial_velocity);
  diagnostic.reset(T(1), initial_position, T{}, initial_velocity);
  if constexpr (HasFF) manual_ref = external_profile.reference();
  for (int k = 0; k < 512; ++k) {
    const T goal = T((k / 13 * 17 % 33) - 16) / T(8);
    const T measurement = T((k * 7 % 25) - 12) / T(8);
    const T dt = T(1 + k % 4) / T(16);
    const auto ref = external_profile.update(goal, dt);
    manual.set_target(ref.position);
    if constexpr (HasFF) manual_ref = ref;
    integrated.set_target(goal);
    const T output = integrated.update(measurement, dt);
    EXPECT_EQ(output, manual.update(measurement, dt)) << "step " << k;
    diagnostic.set_target(goal);
    const auto terms = diagnostic.update_with_terms(measurement, dt);
    EXPECT_EQ(std::bit_cast<Bits>(terms.output), std::bit_cast<Bits>(output));
    EXPECT_EQ(diagnostic.profiler().reference().position, ref.position);
    EXPECT_EQ(diagnostic.profiler().reference().velocity, ref.velocity);
    EXPECT_EQ(diagnostic.profiler().reference().acceleration, ref.acceleration);
    EXPECT_EQ(terms.feedforward.has_value(), HasFF);
    if constexpr (HasFF) {
      EXPECT_EQ(diagnostic.feedforward().calls, k + 1);
      EXPECT_EQ(*terms.feedforward,
                T(0.5) * ref.velocity + T(0.125) * ref.acceleration);
    }
    const auto observed = integrated.profiler().reference();
    EXPECT_EQ(observed.position, ref.position);
    EXPECT_EQ(observed.velocity, ref.velocity);
    EXPECT_EQ(observed.acceleration, ref.acceleration);
    if constexpr (HasFF) {
      EXPECT_EQ(integrated.feedforward().calls, k + 1);
      EXPECT_EQ(integrated.feedforward().target, ref.position);
      EXPECT_EQ(integrated.feedforward().period, dt);
      EXPECT_EQ(integrated.feedforward().ref.acceleration, ref.acceleration);
    }
  }
}

template <std::floating_point T, AntiWindup Aw>
void CheckProfileConfigurations() {
  CheckProfileComposition<T, Aw, OutputRate::none, false>();
  CheckProfileComposition<T, Aw, OutputRate::none, true>();
  CheckProfileComposition<T, Aw, OutputRate::slew, false>();
  CheckProfileComposition<T, Aw, OutputRate::slew, true>();
}

TEST(Controller, IntegratedProfileMatchesExplicitComposition) {
  CheckProfileConfigurations<float, AntiWindup::none>();
  CheckProfileConfigurations<double, AntiWindup::none>();
  CheckProfileConfigurations<float, AntiWindup::partial_integration>();
  CheckProfileConfigurations<double, AntiWindup::partial_integration>();
}

TEST(Controller, TermsDistinguishAbsentAndZeroFeedforward) {
  constexpr ControllerConfig<double> config{.pid = {.kp = 2}};
  Controller plain{config};
  Controller with_ff{config, StatefulFeedforward{.gain = 0}};
  plain.set_target(1);
  with_ff.set_target(1);
  auto plain_terms = plain.update_with_terms(0, std::chrono::milliseconds{250});
  auto ff_terms = with_ff.update_with_terms(0, 0.25);
  static_assert(
      std::same_as<decltype(plain_terms), pidstack::ControlTerms<double>>);
  static_assert(noexcept(plain.update_with_terms(0, 0.25)));
  EXPECT_FALSE(plain_terms.feedforward.has_value());
  ASSERT_TRUE(ff_terms.feedforward.has_value());
  EXPECT_DOUBLE_EQ(*ff_terms.feedforward, 0);
  EXPECT_DOUBLE_EQ(ff_terms.output, plain_terms.output);
  EXPECT_EQ(with_ff.feedforward().calls, 1);
  EXPECT_DOUBLE_EQ(with_ff.feedforward().elapsed, 0.25);
}

TEST(Controller, TermsReportEffectiveBoundsAndAdoptedSlewOrigin) {
  Controller<double, AntiWindup::partial_integration, OutputRate::slew> c(
      {.pid = {.ki = 1}, .output_bounds = {-2, 2}, .output_rate = {1, 1}});
  c.reset(0, 0, 10);  // Disjoint amplitude and reachable intervals.
  const auto forced = c.update_with_terms(0, 1);
  EXPECT_DOUBLE_EQ(forced.effective_bounds.lower, 2);
  EXPECT_DOUBLE_EQ(forced.effective_bounds.upper, 2);
  EXPECT_DOUBLE_EQ(forced.integral, 0);
  EXPECT_DOUBLE_EQ(forced.unclamped_output, 0);
  EXPECT_DOUBLE_EQ(forced.output, 2);
  EXPECT_DOUBLE_EQ(c.update(0, 1), 1);  // Starts from the adopted output.
  const auto next = c.update_with_terms(0, 1);
  EXPECT_DOUBLE_EQ(next.effective_bounds.lower, 0);
  EXPECT_DOUBLE_EQ(next.effective_bounds.upper, 2);
  EXPECT_DOUBLE_EQ(next.output, 0);
}

}  // namespace
