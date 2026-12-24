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

  [[nodiscard]] static auto validate(config_type config) noexcept -> bool {
    return std::isfinite(config.tau) && config.tau >= T{};
  }

  [[nodiscard]] constexpr auto config() const noexcept -> config_type {
    return config_;
  }

  auto configure(config_type config) noexcept -> bool {
    if (!validate(config)) return false;
    config_ = config;
    return true;
  }

  // Precondition: finite initial value.
  constexpr void reset(T value = {}) noexcept { value_ = value; }

  // Precondition: finite x, finite positive dt in seconds and representable
  // intermediates/result. No per-cycle validation or hidden clamping.
  auto update(T x, T dt) noexcept -> T {
    const T tau = config_.tau;
    if (tau == T{}) return value_ = x;
    // Compute the smaller weight directly to avoid rounding it away.
    if (dt >= tau) {
      const T ratio = tau / dt;
      return value_ = std::lerp(x, value_, ratio / (T{1} + ratio));
    }
    const T ratio = dt / tau;
    return value_ = std::lerp(value_, x, ratio / (T{1} + ratio));
  }

  template <class Rep, class Period>
  auto update(T x, std::chrono::duration<Rep, Period> dt) noexcept -> T {
    return update(x, std::chrono::duration<T>(dt).count());
  }

 private:
  config_type config_;
  T value_{};
};

}  // namespace pidstack
