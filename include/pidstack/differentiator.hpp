#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>

namespace pidstack {

template <std::floating_point T>
struct DifferentiatorConfig {
  T tau{};
};

template <std::floating_point T>
class Differentiator {
 public:
  using config_type = DifferentiatorConfig<T>;

  // Precondition: validate(config) is true.
  explicit constexpr Differentiator(config_type config = {}) noexcept
      : config_(config) {}

  [[nodiscard]] static bool validate(config_type config) noexcept {
    return std::isfinite(config.tau) && config.tau >= T{};
  }

  [[nodiscard]] constexpr config_type config() const noexcept {
    return config_;
  }

  bool configure(config_type config) noexcept {
    if (!validate(config)) return false;
    config_ = config;
    return true;
  }

  // Precondition: both initial states are finite.
  constexpr void reset(T previous = {}, T derivative = {}) noexcept {
    previous_ = previous;
    derivative_ = derivative;
  }

  // Backward Euler: q = (tau*q_prev + x - x_prev) / (tau + dt).
  // Precondition: finite x; finite positive dt (seconds); representable
  // input difference, intermediate terms and result.
  T update(T x, T dt) noexcept {
    const T delta = x - previous_;
    const T tau = config_.tau;
    if (tau == T{}) {
      derivative_ = delta / dt;
    } else {
      // Avoid forming delta/dt and tau+dt when both are unnecessary.
      const T scale = std::max(tau, dt);
      const T denominator = tau / scale + dt / scale;
      derivative_ = std::fma((tau / scale) / denominator, derivative_,
                             (delta / denominator) / scale);
    }
    previous_ = x;
    return derivative_;
  }

  template <class Rep, class Period>
  T update(T x, std::chrono::duration<Rep, Period> dt) noexcept {
    return update(x, std::chrono::duration<T>(dt).count());
  }

 private:
  config_type config_;
  T previous_{};
  T derivative_{};
};

}  // namespace pidstack
