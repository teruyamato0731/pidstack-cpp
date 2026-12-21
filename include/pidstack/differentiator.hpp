#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>

namespace pidstack {
namespace detail {

template <std::floating_point T>
T backward_euler_difference(T delta, T previous, T tau, T dt) noexcept {
  if (tau == T{}) return delta / dt;
  // Avoid forming delta/dt and tau+dt for the filtered case.
  const T scale = std::max(tau, dt);
  const T denominator = tau / scale + dt / scale;
  return std::fma((tau / scale) / denominator, previous,
                  (delta / denominator) / scale);
}

}  // namespace detail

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
    derivative_ = detail::backward_euler_difference(x - previous_, derivative_,
                                                    config_.tau, dt);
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
