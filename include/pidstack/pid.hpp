#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>

#include "differentiator.hpp"
#include "range.hpp"

namespace pidstack {

enum class AntiWindup { none, partial_integration };

namespace detail {
struct PidAccess;
}  // namespace detail

template <std::floating_point T>
struct PidConfig {
  T kp{};
  T ki{};
  T kd{};
  T beta{1};
  T gamma{1};
  T tau_d{};
};

template <std::floating_point T, AntiWindup Aw = AntiWindup::none>
  requires(Aw == AntiWindup::none || Aw == AntiWindup::partial_integration)
class Pid {
 public:
  using config_type = PidConfig<T>;

  // Precondition: validate(config) is true.
  explicit constexpr Pid(config_type config = {}) noexcept : config_(config) {}

  [[nodiscard]] static auto validate(config_type c) noexcept -> bool {
    return std::isfinite(c.kp) && std::isfinite(c.ki) && std::isfinite(c.kd) &&
           std::isfinite(c.beta) && std::isfinite(c.gamma) &&
           std::isfinite(c.tau_d) && c.tau_d >= T{};
  }

  [[nodiscard]] constexpr auto config() const noexcept -> config_type {
    return config_;
  }

  auto configure(config_type c) noexcept -> bool {
    if (!validate(c)) return false;
    if (c.ki == T{}) integral_ = T{};
    config_ = c;
    return true;
  }

  // Precondition: both previous samples are finite.
  constexpr void reset(T target = {}, T measurement = {}) noexcept {
    integral_ = derivative_ = T{};
    target_ = target;
    measurement_ = measurement;
  }

  // Preconditions: finite samples, positive finite seconds, valid output
  // bounds, and representable arithmetic.
  auto update(T target, T measurement, T dt, Range<T> bounds = {}) noexcept
      -> T {
    return update_impl<false>(target, measurement, dt, bounds, T{});
  }

  template <class Rep, class Period>
  auto update(T target, T measurement, std::chrono::duration<Rep, Period> dt,
              Range<T> bounds = {}) noexcept -> T {
    return update(target, measurement, std::chrono::duration<T>(dt).count(),
                  bounds);
  }

 private:
  friend struct detail::PidAccess;

  template <bool WithFeedforward>
  auto update_impl(T target, T measurement, T dt, Range<T> bounds,
                   T ff) noexcept -> T {
    const auto total = [&](T feedback) noexcept {
      if constexpr (WithFeedforward)
        return feedback + ff;
      else
        return feedback;
    };
    const auto [kp, ki, kd, beta, gamma, tau] = config_;
    const T p = kp == T{} ? T{} : kp * (beta * target - measurement);
    const T reference_delta = gamma == T{} ? T{} : gamma * (target - target_);
    derivative_ = detail::backward_euler_difference(
        reference_delta - (measurement - measurement_), derivative_, tau, dt);
    target_ = target;
    measurement_ = measurement;
    const T pd = p + (kd == T{} ? T{} : kd * derivative_);

    if (ki != T{}) {
      T increment = ki * (target - measurement) * dt;
      if constexpr (Aw == AntiWindup::partial_integration) {
        const T before = total(pd + integral_);
        if (increment > T{} && std::isfinite(bounds.upper)) {
          increment = before >= bounds.upper
                          ? T{}
                          : std::min(increment, bounds.upper - before);
        } else if (increment < T{} && std::isfinite(bounds.lower)) {
          increment = before <= bounds.lower
                          ? T{}
                          : std::max(increment, bounds.lower - before);
        }
      }
      integral_ += increment;
    }
    return bounds.clamp(total(pd + integral_));
  }

  config_type config_;
  T integral_{};
  T derivative_{};
  T target_{};
  T measurement_{};
};

namespace detail {

// Controller supplies the user-defined FF without exposing a scalar FF
// argument in the public Pid API or duplicating the PID/AW kernel.
struct PidAccess {
  template <std::floating_point T, AntiWindup Aw>
  static auto update_with_feedforward(Pid<T, Aw>& pid, T target, T measurement,
                                      T dt, Range<T> bounds, T ff) noexcept
      -> T {
    return pid.template update_impl<true>(target, measurement, dt, bounds, ff);
  }
};

}  // namespace detail
}  // namespace pidstack
