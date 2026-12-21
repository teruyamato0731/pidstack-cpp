#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>

#include "differentiator.hpp"
#include "range.hpp"

namespace pidstack {

enum class AntiWindup { none, partial_integration };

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

  [[nodiscard]] static bool validate(config_type c) noexcept {
    return std::isfinite(c.kp) && std::isfinite(c.ki) && std::isfinite(c.kd) &&
           std::isfinite(c.beta) && std::isfinite(c.gamma) &&
           std::isfinite(c.tau_d) && c.tau_d >= T{};
  }

  [[nodiscard]] constexpr config_type config() const noexcept {
    return config_;
  }

  bool configure(config_type c) noexcept {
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
  T update(T target, T measurement, T dt, Range<T> bounds = {}) noexcept {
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
        const T before = pd + integral_;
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
    return bounds.clamp(pd + integral_);
  }

  template <class Rep, class Period>
  T update(T target, T measurement, std::chrono::duration<Rep, Period> dt,
           Range<T> bounds = {}) noexcept {
    return update(target, measurement, std::chrono::duration<T>(dt).count(),
                  bounds);
  }

 private:
  config_type config_;
  T integral_{};
  T derivative_{};
  T target_{};
  T measurement_{};
};

}  // namespace pidstack
