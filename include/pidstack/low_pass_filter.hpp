#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>

namespace pidstack {

template <std::floating_point T>
struct LowPassFilterConfig {
  T tau{};
};

template <std::floating_point T>
class LowPassFilter {
 public:
  using config_type = LowPassFilterConfig<T>;

  // Precondition: validate(config) is true.
  explicit constexpr LowPassFilter(config_type config = {}) noexcept
      : config_(config) {}

  [[nodiscard]] static bool validate(config_type config) noexcept {
    return std::isfinite(config.tau) && config.tau >= T{};
  }

  [[nodiscard]] constexpr config_type config() const noexcept { return config_; }

  bool configure(config_type config) noexcept {
    if (!validate(config)) return false;
    config_ = config;
    return true;
  }

  // Precondition: finite initial value.
  constexpr void reset(T value = {}) noexcept { value_ = value; }

  // Precondition: finite x, finite positive dt in seconds and representable
  // intermediates/result. No per-cycle validation or hidden clamping.
  T update(T x, T dt) noexcept {
    const T tau = config_.tau;
    if (tau == T{}) return value_ = x;
    const T alpha = dt >= tau ? T{1} / (T{1} + tau / dt)
                              : (dt / tau) / (T{1} + dt / tau);
    return value_ = std::lerp(value_, x, alpha);
  }

  template <class Rep, class Period>
  T update(T x, std::chrono::duration<Rep, Period> dt) noexcept {
    return update(x, std::chrono::duration<T>(dt).count());
  }

 private:
  config_type config_;
  T value_{};
};

}  // namespace pidstack
