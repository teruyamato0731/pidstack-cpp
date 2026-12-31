#include <chrono>
#include <concepts>
#include <pidstack/pidstack.hpp>

// Runtime inputs prevent constant folding of the update. Every build selects
// one concrete controller configuration and keeps one persistent state object.
namespace {

#ifdef PIDSTACK_PROBE_DOUBLE
using Real = double;
#else
using Real = float;
#endif

using namespace pidstack;

struct ScalarFeedforward {
  Real gain{0.5};
  auto operator()(Real target, Real /*dt*/) const noexcept -> Real {
    return gain * target;
  }
};

struct MotionFeedforward {
  Real kv{0.5};
  Real ka{0.125};

  auto operator()(const ProfileReference<Real>& ref, Real /*dt*/) const noexcept
      -> Real {
    return kv * ref.velocity + ka * ref.acceleration;
  }
};

// Bits select output slew, feedforward and profiling, respectively.
template <unsigned Mode>
constexpr auto make_controller() noexcept {
  constexpr bool slew = (Mode & 1) != 0;
  constexpr bool ff = (Mode & 2) != 0;
  constexpr bool profile = (Mode & 4) != 0;
  auto builder = [] {
    auto basic =
        controller_builder<Real>()
            .with_pid(
                {.kp = 2, .ki = 0.5, .kd = 0.125, .gamma = 0, .tau_d = 0.25})
            .with_output_bounds({-1, 1});
    if constexpr (slew)
      return basic.with_output_rate({.rise_rate = 2, .fall_rate = 3});
    else
      return basic;
  }();
  constexpr TrapezoidalProfilerConfig<Real> limits{.max_velocity = 1,
                                                   .max_acceleration = 2};
  if constexpr (profile && ff)
    return builder.template with_anti_windup<AntiWindup::partial_integration>()
        .with_feedforward(MotionFeedforward{})
        .with_profiler(TrapezoidalProfiler{limits})
        .build();
  else if constexpr (profile)
    return builder.template with_anti_windup<AntiWindup::partial_integration>()
        .with_profiler(TrapezoidalProfiler{limits})
        .build();
  else if constexpr (ff)
    return builder.template with_anti_windup<AntiWindup::partial_integration>()
        .with_feedforward(ScalarFeedforward{})
        .build();
  else
    return builder.template with_anti_windup<AntiWindup::partial_integration>()
        .build();
}

constexpr Range<Real> interval{-1, 1};
static_assert(interval.clamp(2) == 1);
static_assert(interval.clamp(-2) == -1);
static_assert(RateLimiterConfig<Real>::symmetric(2).rise_rate == 2);

}  // namespace

extern "C" {
// External symbol permits inspection of the complete C++ object size.
constinit auto pidstack_probe_state = make_controller<PIDSTACK_PROBE_MODE>();

// A link-only entry point, not a reset handler or bootable firmware.
#ifdef PIDSTACK_PROBE_TERMS
auto pidstack_probe_entry(Real target, Real measured, Real dt) noexcept
    -> ControlTerms<Real> {
  pidstack_probe_state.set_target(target);
  return pidstack_probe_state.update_with_terms(
      measured, std::chrono::duration<Real>(dt));
}
#else
auto pidstack_probe_entry(Real target, Real measured, Real dt) noexcept
    -> Real {
  pidstack_probe_state.set_target(target);
  return pidstack_probe_state.update(measured, std::chrono::duration<Real>(dt));
}
#endif
}
