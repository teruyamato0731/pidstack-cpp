#pragma once

#include <chrono>
#include <cmath>
#include <concepts>

#include "range.hpp"

namespace pidstack {

template <std::floating_point T>
struct RateLimiterConfig {
  T rise_rate{};
  T fall_rate{};

  [[nodiscard]] static constexpr auto symmetric(T rate) noexcept
      -> RateLimiterConfig {
    return {rate, rate};
  }
};

template <std::floating_point T>
class RateLimiter {
 public:
  using config_type = RateLimiterConfig<T>;

  // Precondition: validate(config) is true.
  explicit constexpr RateLimiter(config_type config = {}) noexcept
      : config_(config) {}

  [[nodiscard]] static auto validate(config_type config) noexcept -> bool {
    return std::isfinite(config.rise_rate) && std::isfinite(config.fall_rate) &&
           config.rise_rate >= T{} && config.fall_rate >= T{};
  }

  [[nodiscard]] constexpr auto config() const noexcept -> config_type {
    return config_;
  }

  auto configure(config_type config) noexcept -> bool {
    if (!validate(config)) return false;
    config_ = config;
    return true;
  }

  // Precondition: finite initial output.
  constexpr void reset(T value = {}) noexcept { value_ = value; }

  // Nonmutating query. Precondition: finite positive dt (seconds),
  // finite and representable rate products and interval endpoints.
  [[nodiscard]] constexpr auto reachable(T dt) const noexcept -> Range<T> {
    return {value_ - config_.fall_rate * dt, value_ + config_.rise_rate * dt};
  }

  template <class Rep, class Period>
  [[nodiscard]] auto reachable(
      std::chrono::duration<Rep, Period> dt) const noexcept -> Range<T> {
    return reachable(std::chrono::duration<T>(dt).count());
  }

  // Precondition: finite input and valid reachable(dt).
  constexpr auto update(T x, T dt) noexcept -> T {
    return value_ = reachable(dt).clamp(x);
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
