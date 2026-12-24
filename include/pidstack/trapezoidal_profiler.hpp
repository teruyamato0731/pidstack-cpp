#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>

namespace pidstack {

template <std::floating_point T>
struct TrapezoidalProfilerConfig {
  T max_velocity{1};
  T max_acceleration{1};
};

template <std::floating_point T>
struct ProfileReference {
  T position{};
  T velocity{};
  T acceleration{};
};

// One-dimensional, symmetric acceleration/velocity-limited reference.
// The terminal velocity is zero. An infeasibly close moving goal can require
// passing the goal, braking, and returning; no discontinuous velocity clamp.
template <std::floating_point T>
class TrapezoidalProfiler {
 public:
  using config_type = TrapezoidalProfilerConfig<T>;
  using reference_type = ProfileReference<T>;

  // Precondition: validate(config) is true.
  explicit constexpr TrapezoidalProfiler(config_type config = {}) noexcept
      : config_(config) {}

  [[nodiscard]] static auto validate(config_type config) noexcept -> bool {
    return std::isfinite(config.max_velocity) &&
           std::isfinite(config.max_acceleration) &&
           config.max_velocity > T{} && config.max_acceleration > T{};
  }

  [[nodiscard]] constexpr auto config() const noexcept -> config_type {
    return config_;
  }

  // A tighter limit may be incompatible with the current reference velocity.
  // Reject it without modifying the configuration or the active profile.
  auto configure(config_type config) noexcept -> bool {
    if (!validate(config) ||
        std::abs(reference_.velocity) > config.max_velocity)
      return false;
    config_ = config;
    elapsed_ = unplanned_elapsed;
    return true;
  }

  // Preconditions: finite position and velocity, |velocity| <= max_velocity.
  // The reset sample's acceleration is zero until the next update.
  constexpr void reset(T position = {}, T velocity = {}) noexcept {
    reference_ = {position, velocity, T{}};
    elapsed_ = unplanned_elapsed;
  }

  [[nodiscard]] constexpr auto reference() const noexcept -> reference_type {
    return reference_;
  }

  // Preconditions: finite goal, finite positive seconds, valid configuration,
  // and representable intermediate arithmetic. Acceleration is right-continuous
  // at phase boundaries; it is zero once the terminal state is reached.
  auto update(T goal, T dt) noexcept -> reference_type {
    if (elapsed_ == unplanned_elapsed || goal != plan_.goal) {
      plan_ = make_plan(goal);
      elapsed_ = T{};
      elapsed_error_ = T{};
    }
    const T remaining = (plan_.end_time - elapsed_) + elapsed_error_;
    if (dt >= remaining) {
      elapsed_ = plan_.end_time;
      elapsed_error_ = T{};
      return reference_ = {goal, T{}, T{}};
    }
    // Compensated addition retains small time increments lost to rounding
    // in long profiles. The exact accumulated time is approximated by
    // elapsed_ - elapsed_error_.
    const T increment = dt - elapsed_error_;
    const T next = elapsed_ + increment;
    elapsed_error_ = (next - elapsed_) - increment;
    elapsed_ = next;
    return reference_ = sample(elapsed_);
  }

  template <class Rep, class Period>
  auto update(T goal,
                        std::chrono::duration<Rep, Period> dt) noexcept -> reference_type {
    return update(goal, std::chrono::duration<T>(dt).count());
  }

 private:
  static constexpr T unplanned_elapsed{-1};

  struct Plan {
    T start{};
    T goal{};
    T initial_velocity{};
    T signed_peak_velocity{};
    T end_acceleration{};
    T end_cruise{};
    T end_time{};
  };

  auto make_plan(T goal) const noexcept -> Plan {
    const T a = config_.max_acceleration;
    const T v = config_.max_velocity;
    const T delta = goal - reference_.position;
    const T initial = reference_.velocity;
    const T stopping_distance = (initial / a) * (std::abs(initial) / T{2});
    // Choose the direction from the point at which braking would stop us,
    // rather than from the current position. This also handles target
    // reversals.
    const T direction = delta < stopping_distance ||
                                (delta == stopping_distance && initial < T{})
                            ? T{-1}
                            : T{1};
    const T u = direction * initial;
    const T distance = direction * delta;
    // Extend the acceleration phase backwards to a virtual zero-velocity
    // start. The complete profile then begins/ends at zero velocity.
    const T full_distance = std::max(T{}, distance + (u / a) * (u / T{2}));
    const T full_speed_distance = v * (v / a);

    T peak = v;
    T cruise_time{};
    if (full_distance < full_speed_distance) {
      // Guard the zero-duration braking boundary against floating-point
      // rounding; the initial forward velocity is itself admissible.
      peak = std::clamp(std::sqrt(a * full_distance), std::max(u, T{}), v);
    } else {
      cruise_time = (full_distance - full_speed_distance) / v;
    }
    const T acceleration_time = (peak - u) / a;
    const T end_cruise = acceleration_time + cruise_time;
    return {reference_.position,
            goal,
            u,
            direction * peak,
            acceleration_time,
            end_cruise,
            end_cruise + peak / a};
  }

  auto sample(T t) const noexcept -> reference_type {
    const T a = config_.max_acceleration;
    const auto& p = plan_;
    // The signed peak encodes the direction without another stored scalar.
    const T s = std::copysign(T{1}, p.signed_peak_velocity);
    const T peak = std::abs(p.signed_peak_velocity);
    if (t < p.end_acceleration) {
      const T velocity = std::min(peak, p.initial_velocity + a * t);
      return {p.start + s * (p.initial_velocity + a * t / T{2}) * t,
              s * velocity, s * a};
    }
    if (t < p.end_cruise) {
      const T acceleration_distance =
          (p.initial_velocity / T{2} + peak / T{2}) * p.end_acceleration;
      return {p.start +
                  s * (acceleration_distance + peak * (t - p.end_acceleration)),
              s * peak, T{}};
    }
    if (t < p.end_time) {
      // Evaluate backwards from the exact terminal position to avoid
      // accumulating integration error near the endpoint.
      const T remaining = p.end_time - t;
      const T velocity = std::min(peak, a * remaining);
      return {p.goal - s * (velocity / T{2}) * remaining, s * velocity, -s * a};
    }
    return {p.goal, T{}, T{}};
  }

  config_type config_;
  reference_type reference_{};
  Plan plan_{};
  T elapsed_{unplanned_elapsed};
  T elapsed_error_{};
};

template <std::floating_point T>
TrapezoidalProfiler(TrapezoidalProfilerConfig<T>) -> TrapezoidalProfiler<T>;

}  // namespace pidstack
