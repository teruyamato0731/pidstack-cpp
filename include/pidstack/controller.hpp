#pragma once

#include <chrono>
#include <cmath>
#include <concepts>
#include <type_traits>

#include "pid.hpp"
#include "range.hpp"
#include "rate_limiter.hpp"

namespace pidstack {
namespace detail {

struct UnconstrainedOutputRate {};

}  // namespace detail

template <std::floating_point T, bool LimitOutputRate = false>
struct ControllerConfig {
  PidConfig<T> pid{};
  Range<T> output_bounds{};
  [[no_unique_address]] std::conditional_t<
      LimitOutputRate, RateLimiterConfig<T>, detail::UnconstrainedOutputRate>
      output_rate{};
};

template <std::floating_point T, AntiWindup Aw = AntiWindup::none,
          bool LimitOutputRate = false>
class Controller {
 public:
  using config_type = ControllerConfig<T, LimitOutputRate>;

  // Precondition: validate(config) is true.
  explicit constexpr Controller(config_type config = {}) noexcept
      : pid_(config.pid),
        output_bounds_(config.output_bounds),
        output_rate_(make_output_rate(config)) {}

  [[nodiscard]] static bool validate(config_type c) noexcept {
    if (!Pid<T, Aw>::validate(c.pid) || !c.output_bounds.validate())
      return false;
    if constexpr (LimitOutputRate)
      return RateLimiter<T>::validate(c.output_rate);
    return true;
  }

  [[nodiscard]] constexpr config_type config() const noexcept {
    if constexpr (LimitOutputRate) {
      return {pid_.config(), output_bounds_, output_rate_.config()};
    } else {
      return {pid_.config(), output_bounds_};
    }
  }

  bool configure(config_type c) noexcept {
    if (!validate(c)) return false;
    pid_.configure(c.pid);
    output_bounds_ = c.output_bounds;
    if constexpr (LimitOutputRate) output_rate_.configure(c.output_rate);
    return true;
  }

  // Precondition: finite target.
  constexpr void set_target(T target) noexcept { target_ = target; }

  // Preconditions: finite samples and previous adopted output. With output
  // rate limiting disabled, previous_output is ignored.
  constexpr void reset(T target = {}, T measurement = {},
                       T previous_output = {}) noexcept {
    target_ = target;
    pid_.reset(target, measurement);
    if constexpr (LimitOutputRate) output_rate_.reset(previous_output);
  }

  // Preconditions: finite measurement, valid configuration, positive finite
  // seconds and representable intermediate arithmetic.
  T update(T measurement, T dt) noexcept {
    if constexpr (LimitOutputRate) {
      const auto effective =
          output_bounds_.constrain(output_rate_.reachable(dt));
      const T adopted = pid_.update(target_, measurement, dt, effective);
      // The amplitude constraint may put the adopted output outside the
      // reachable interval. Do not clamp it into that interval a second time.
      output_rate_.reset(adopted);
      return adopted;
    } else {
      return pid_.update(target_, measurement, dt, output_bounds_);
    }
  }

  template <class Rep, class Period>
  T update(T measurement, std::chrono::duration<Rep, Period> dt) noexcept {
    return update(measurement, std::chrono::duration<T>(dt).count());
  }

 private:
  using OutputRate = std::conditional_t<LimitOutputRate, RateLimiter<T>,
                                        detail::UnconstrainedOutputRate>;

  static constexpr OutputRate make_output_rate(config_type c) noexcept {
    if constexpr (LimitOutputRate) {
      return OutputRate{c.output_rate};
    } else {
      return {};
    }
  }

  Pid<T, Aw> pid_;
  Range<T> output_bounds_;
  [[no_unique_address]] OutputRate output_rate_;
  T target_{};
};

}  // namespace pidstack
