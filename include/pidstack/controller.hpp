#pragma once

#include <chrono>
#include <cmath>
#include <concepts>
#include <functional>
#include <type_traits>
#include <utility>

#include "pid.hpp"
#include "range.hpp"
#include "rate_limiter.hpp"

namespace pidstack {
namespace detail {

struct UnconstrainedOutputRate {};
struct NoFeedforward {};

template <class F, class T>
concept FeedforwardFor = std::is_object_v<F> &&
                         std::is_nothrow_move_constructible_v<F> &&
                         std::is_nothrow_destructible_v<F> &&
                         std::is_nothrow_invocable_r_v<T, F&, T, T>;

}  // namespace detail

enum class OutputRate { none, slew };

template <std::floating_point T, OutputRate Rate = OutputRate::none>
  requires(Rate == OutputRate::none || Rate == OutputRate::slew)
struct ControllerConfig {
  PidConfig<T> pid{};
  Range<T> output_bounds{};
};

// Keep the two configuration shapes as aggregates. The unbounded-rate
// configuration deliberately has no output_rate field.
template <std::floating_point T>
struct ControllerConfig<T, OutputRate::slew> {
  PidConfig<T> pid{};
  Range<T> output_bounds{};
  RateLimiterConfig<T> output_rate{};
};

template <std::floating_point T, AntiWindup Aw = AntiWindup::none,
          OutputRate Rate = OutputRate::none, class Feedforward = detail::NoFeedforward>
  requires((Rate == OutputRate::none || Rate == OutputRate::slew) &&
           (std::same_as<Feedforward, detail::NoFeedforward> ||
            detail::FeedforwardFor<Feedforward, T>))
class Controller {
  static constexpr bool has_output_slew = Rate == OutputRate::slew;
  static constexpr bool has_feedforward =
      !std::same_as<Feedforward, detail::NoFeedforward>;

 public:
  using config_type = ControllerConfig<T, Rate>;

  // Precondition: validate(config) is true.
  explicit constexpr Controller(config_type config = {}) noexcept
    requires std::same_as<Feedforward, detail::NoFeedforward>
      : pid_(config.pid),
        output_bounds_(config.output_bounds),
        output_rate_(make_output_rate(config)),
        feedforward_{} {}

  // Own the callable; every update invokes it once with target and seconds.
  explicit constexpr Controller(config_type config, Feedforward ff) noexcept
    requires(!std::same_as<Feedforward, detail::NoFeedforward>)
      : pid_(config.pid),
        output_bounds_(config.output_bounds),
        output_rate_(make_output_rate(config)),
        feedforward_(std::move(ff)) {}

  [[nodiscard]] constexpr Feedforward& feedforward() noexcept
    requires(has_feedforward)
  {
    return feedforward_;
  }

  [[nodiscard]] constexpr const Feedforward& feedforward() const noexcept
    requires(has_feedforward)
  {
    return feedforward_;
  }

  [[nodiscard]] static bool validate(config_type c) noexcept {
    if (!Pid<T, Aw>::validate(c.pid) || !c.output_bounds.validate())
      return false;
    if constexpr (has_output_slew)
      return RateLimiter<T>::validate(c.output_rate);
    return true;
  }

  [[nodiscard]] constexpr config_type config() const noexcept {
    if constexpr (has_output_slew) {
      return {pid_.config(), output_bounds_, output_rate_.config()};
    } else {
      return {pid_.config(), output_bounds_};
    }
  }

  bool configure(config_type c) noexcept {
    if (!validate(c)) return false;
    pid_.configure(c.pid);
    output_bounds_ = c.output_bounds;
    if constexpr (has_output_slew) output_rate_.configure(c.output_rate);
    return true;
  }

  // Precondition: finite target.
  constexpr void set_target(T target) noexcept { target_ = target; }

  // Preconditions: finite samples and previous adopted output. With output
  // rate limiting disabled, previous_output is ignored. FF state is untouched.
  constexpr void reset(T target = {}, T measurement = {},
                       T previous_output = {}) noexcept {
    target_ = target;
    pid_.reset(target, measurement);
    if constexpr (has_output_slew) output_rate_.reset(previous_output);
  }

  // Preconditions: finite measurement, valid configuration, positive finite
  // seconds and representable intermediate arithmetic. If present, FF must
  // produce a finite value and the total command must be representable.
  T update(T measurement, T dt) noexcept {
    if constexpr (has_output_slew) {
      const auto effective =
          output_bounds_.constrain(output_rate_.reachable(dt));
      const T adopted = update_command(measurement, dt, effective);
      // The amplitude constraint may put the adopted output outside the
      // reachable interval. Do not clamp it into that interval a second time.
      output_rate_.reset(adopted);
      return adopted;
    } else {
      return update_command(measurement, dt, output_bounds_);
    }
  }

  template <class Rep, class Period>
  T update(T measurement, std::chrono::duration<Rep, Period> dt) noexcept {
    return update(measurement, std::chrono::duration<T>(dt).count());
  }

 private:
  T update_command(T measurement, T dt, Range<T> effective) noexcept {
    if constexpr (has_feedforward) {
      const T ff = std::invoke(feedforward_, T{target_}, T{dt});
      return detail::PidAccess::update_with_feedforward(
          pid_, target_, measurement, dt, effective, ff);
    } else {
      return pid_.update(target_, measurement, dt, effective);
    }
  }

  using OutputRateState = std::conditional_t<has_output_slew, RateLimiter<T>,
                                             detail::UnconstrainedOutputRate>;

  static constexpr OutputRateState make_output_rate(config_type c) noexcept {
    if constexpr (has_output_slew) {
      return OutputRateState{c.output_rate};
    } else {
      return {};
    }
  }

  Pid<T, Aw> pid_;
  Range<T> output_bounds_;
  [[no_unique_address]] OutputRateState output_rate_;
  [[no_unique_address]] Feedforward feedforward_;
  T target_{};
};

template <std::floating_point T, OutputRate Rate>
class ControllerBuilder {
 public:
  using config_type = ControllerConfig<T, Rate>;

  explicit constexpr ControllerBuilder(config_type config) noexcept
      : config_(config) {}

  [[nodiscard]] constexpr ControllerBuilder with_pid(
      PidConfig<T> pid) const noexcept {
    auto next = config_;
    next.pid = pid;
    return ControllerBuilder{next};
  }

  [[nodiscard]] constexpr ControllerBuilder with_output_bounds(
      Range<T> bounds) const noexcept {
    auto next = config_;
    next.output_bounds = bounds;
    return ControllerBuilder{next};
  }

  [[nodiscard]] constexpr auto with_output_rate(
      RateLimiterConfig<T> rate) const noexcept {
    return ControllerBuilder<T, OutputRate::slew>(
        {config_.pid, config_.output_bounds, rate});
  }

  [[nodiscard]] bool validate() const noexcept {
    // Numerical validity does not depend on anti-windup selection.
    return controller_type<AntiWindup::none>::validate(config_);
  }

  // Precondition: validate() is true.
  template <AntiWindup Aw = AntiWindup::none>
  [[nodiscard]] constexpr auto build() const noexcept {
    return controller_type<Aw>{config_};
  }

  template <AntiWindup Aw = AntiWindup::none, class Feedforward>
    requires detail::FeedforwardFor<Feedforward, T>
  [[nodiscard]] constexpr auto build(Feedforward ff) const noexcept {
    return Controller<T, Aw, Rate, Feedforward>{config_, std::move(ff)};
  }

 private:
  template <AntiWindup Aw>
  using controller_type = Controller<T, Aw, Rate>;

  config_type config_;
};

template <std::floating_point T>
[[nodiscard]] constexpr auto controller_builder() noexcept {
  return ControllerBuilder<T, OutputRate::none>{ControllerConfig<T>{}};
}

template <std::floating_point T, OutputRate Rate>
[[nodiscard]] constexpr auto controller_builder(
    ControllerConfig<T, Rate> config) noexcept {
  return ControllerBuilder<T, Rate>{config};
}

}  // namespace pidstack
