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

enum class OutputRate { none, slew };

namespace detail {

struct UnconstrainedOutputRate {};
struct NoFeedforward {};
struct NoProfiler {};

template <class F, class R>
concept ResetHook =
    requires(F& f, const R& r) {
      { f.reset(r) } noexcept -> std::same_as<void>;
    } || (!requires(F& f, const R& r) { f.reset(r); } &&
          (!requires(F& f) { f.reset(); } || requires(F& f) {
            { f.reset() } noexcept -> std::same_as<void>;
          }));

template <class P, class T>
concept ProfilerFor =
    std::is_object_v<P> && std::is_nothrow_move_constructible_v<P> &&
    std::is_nothrow_destructible_v<P> && requires(P& p, T x, T dt) {
      typename P::reference_type;
      { p.update(x, dt) } noexcept -> std::same_as<typename P::reference_type>;
      {
        std::as_const(p).reference()
      } noexcept -> std::same_as<typename P::reference_type>;
      { p.reset(x, x) } noexcept -> std::same_as<void>;
      requires std::same_as<decltype(p.reference().position), T>;
      requires std::is_object_v<typename P::reference_type>;
      requires std::is_nothrow_destructible_v<typename P::reference_type>;
    };

template <class P, class T>
struct ReferenceType {
  using type = typename P::reference_type;
};

template <class T>
struct ReferenceType<NoProfiler, T> {
  using type = T;
};

template <class P, class T>
using ReferenceTypeFor = typename ReferenceType<P, T>::type;

template <class F, class T, class R = T>
concept FeedforwardFor =
    std::is_object_v<F> && std::is_nothrow_move_constructible_v<F> &&
    std::is_nothrow_destructible_v<F> &&
    std::is_nothrow_invocable_r_v<
        T, F&, std::conditional_t<std::same_as<R, T>, T, const R&>, T> &&
    ResetHook<F, R>;

template <class P, class T>
concept OptionalProfilerFor = std::same_as<P, NoProfiler> || ProfilerFor<P, T>;

template <class F, class P, class T>
concept CompatibleComponents =
    OptionalProfilerFor<P, T> && (std::same_as<F, NoFeedforward> ||
                                  FeedforwardFor<F, T, ReferenceTypeFor<P, T>>);

template <OutputRate Rate>
concept SupportedOutputRate =
    Rate == OutputRate::none || Rate == OutputRate::slew;

}  // namespace detail

template <std::floating_point T, OutputRate Rate = OutputRate::none>
  requires detail::SupportedOutputRate<Rate>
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
          OutputRate Rate = OutputRate::none,
          class Feedforward = detail::NoFeedforward,
          class Profiler = detail::NoProfiler>
  requires detail::SupportedOutputRate<Rate> &&
           detail::CompatibleComponents<Feedforward, Profiler, T>
class Controller {
  static constexpr bool has_output_slew = Rate == OutputRate::slew;
  static constexpr bool has_feedforward =
      !std::same_as<Feedforward, detail::NoFeedforward>;
  static constexpr bool has_profiler =
      !std::same_as<Profiler, detail::NoProfiler>;

  struct ConstructTag {};

 public:
  using config_type = ControllerConfig<T, Rate>;
  using reference_type = detail::ReferenceTypeFor<Profiler, T>;

  // Precondition: validate(config) is true. An optional profiler is
  // independently configured and owned, like the feedforward callable.
  explicit constexpr Controller(config_type config = {}) noexcept
    requires(!has_feedforward && !has_profiler)
      : Controller(config, {}, {}, ConstructTag{}) {}

  explicit constexpr Controller(config_type config, Feedforward ff) noexcept
    requires(has_feedforward && !has_profiler)
      : Controller(config, std::move(ff), {}, ConstructTag{}) {}

  explicit constexpr Controller(config_type config, Profiler profiler) noexcept
    requires(!has_feedforward && has_profiler)
      : Controller(config, {}, std::move(profiler), ConstructTag{}) {}

  explicit constexpr Controller(config_type config, Feedforward ff,
                                Profiler profiler) noexcept
    requires(has_feedforward && has_profiler)
      : Controller(config, std::move(ff), std::move(profiler), ConstructTag{}) {
  }

  [[nodiscard]] constexpr auto feedforward() noexcept -> Feedforward&
    requires(has_feedforward)
  {
    return feedforward_;
  }

  [[nodiscard]] constexpr auto feedforward() const noexcept
      -> const Feedforward&
    requires(has_feedforward)
  {
    return feedforward_;
  }

  [[nodiscard]] constexpr auto profiler() noexcept -> Profiler&
    requires(has_profiler)
  {
    return profiler_;
  }

  [[nodiscard]] constexpr auto profiler() const noexcept -> const Profiler&
    requires(has_profiler)
  {
    return profiler_;
  }

  [[nodiscard]] static auto validate(config_type c) noexcept -> bool {
    if (!Pid<T, Aw>::validate(c.pid) || !c.output_bounds.validate())
      return false;
    if constexpr (has_output_slew)
      return RateLimiter<T>::validate(c.output_rate);
    return true;
  }

  [[nodiscard]] constexpr auto config() const noexcept -> config_type {
    if constexpr (has_output_slew) {
      return {pid_.config(), output_bounds_, output_rate_.config()};
    } else {
      return {pid_.config(), output_bounds_};
    }
  }

  auto configure(config_type c) noexcept -> bool {
    if (!validate(c)) return false;
    pid_.configure(c.pid);
    output_bounds_ = c.output_bounds;
    if constexpr (has_output_slew) output_rate_.configure(c.output_rate);
    return true;
  }

  // Precondition: finite target.
  constexpr void set_target(T target) noexcept { target_ = target; }

  // With a profiler, seed the reference at the measured position and
  // zero velocity; target remains the terminal goal. Otherwise seed the PID
  // with the scalar target as before. A supported FF reset hook is called.
  constexpr void reset(T target = {}, T measurement = {},
                       T previous_output = {}) noexcept {
    reset_state(target, measurement, previous_output, T{});
  }

  // For a moving initial reference, velocity must satisfy the profiler's
  // reset preconditions (e.g. |velocity| <= max_velocity).
  constexpr void reset(T target, T measurement, T previous_output,
                       T reference_velocity) noexcept
    requires(has_profiler)
  {
    reset_state(target, measurement, previous_output, reference_velocity);
  }

  // Preconditions: finite measurement, valid configuration, positive finite
  // seconds and representable intermediate arithmetic. If present, FF must
  // produce a finite value and the total command must be representable.
  auto update(T measurement, T dt) noexcept -> T {
    if constexpr (has_profiler) {
      const auto ref = profiler_.update(target_, dt);
      return update_reference(ref, measurement, dt);
    } else {
      return update_reference(target_, measurement, dt);
    }
  }

  template <class Rep, class Period>
  auto update(T measurement, std::chrono::duration<Rep, Period> dt) noexcept
      -> T {
    return update(measurement, std::chrono::duration<T>(dt).count());
  }

 private:
  constexpr Controller(config_type config, Feedforward&& ff,
                       Profiler&& profiler, ConstructTag) noexcept
      : pid_(config.pid),
        output_bounds_(config.output_bounds),
        output_rate_(make_output_rate(config)),
        feedforward_(std::move(ff)),
        profiler_(std::move(profiler)) {}

  constexpr void reset_feedforward(const reference_type& ref) noexcept {
    if constexpr (has_feedforward) {
      if constexpr (requires { feedforward_.reset(ref); }) {
        feedforward_.reset(ref);
      } else if constexpr (requires { feedforward_.reset(); }) {
        feedforward_.reset();
      }
    }
  }

  constexpr void reset_state(T target, T measurement, T previous_output,
                             T reference_velocity) noexcept {
    target_ = target;
    if constexpr (has_profiler) {
      profiler_.reset(measurement, reference_velocity);
      const auto ref = profiler_.reference();
      pid_.reset(ref.position, measurement);
      reset_feedforward(ref);
    } else {
      pid_.reset(target, measurement);
      reset_feedforward(target);
    }
    if constexpr (has_output_slew) output_rate_.reset(previous_output);
  }

  auto update_reference(const reference_type& ref, T measurement, T dt) noexcept
      -> T {
    if constexpr (has_output_slew) {
      const auto effective =
          output_bounds_.constrain(output_rate_.reachable(dt));
      const T adopted = update_command(ref, measurement, dt, effective);
      // The amplitude constraint may put the adopted output outside the
      // reachable interval. Do not clamp it into that interval a second time.
      output_rate_.reset(adopted);
      return adopted;
    } else {
      return update_command(ref, measurement, dt, output_bounds_);
    }
  }

  auto update_command(const reference_type& ref, T measurement, T dt,
                      Range<T> effective) noexcept -> T {
    const T position = [&] {
      if constexpr (has_profiler)
        return ref.position;
      else
        return ref;
    }();
    if constexpr (has_feedforward) {
      const T ff = [&]() -> T {
        if constexpr (has_profiler)
          return std::invoke(feedforward_, ref, T{dt});
        else
          return std::invoke(feedforward_, T{ref}, T{dt});
      }();
      return detail::PidAccess::update_with_feedforward(
          pid_, position, measurement, dt, effective, ff);
    } else {
      return pid_.update(position, measurement, dt, effective);
    }
  }

  using OutputRateState = std::conditional_t<has_output_slew, RateLimiter<T>,
                                             detail::UnconstrainedOutputRate>;

  static constexpr auto make_output_rate(config_type c) noexcept
      -> OutputRateState {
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
  [[no_unique_address]] Profiler profiler_;
  T target_{};
};

template <std::floating_point T, OutputRate Rate>
Controller(ControllerConfig<T, Rate>) -> Controller<T, AntiWindup::none, Rate>;

// Prefer the established FF interpretation if an unusual type implements
// both callable and profiler contracts. Explicit template arguments remain
// available for that case.
template <std::floating_point T, OutputRate Rate, class F>
  requires detail::FeedforwardFor<F, T>
Controller(ControllerConfig<T, Rate>, F)
    -> Controller<T, AntiWindup::none, Rate, F>;

template <std::floating_point T, OutputRate Rate, class P>
  requires(detail::ProfilerFor<P, T> && !detail::FeedforwardFor<P, T>)
Controller(ControllerConfig<T, Rate>, P)
    -> Controller<T, AntiWindup::none, Rate, detail::NoFeedforward, P>;

template <std::floating_point T, OutputRate Rate, class F, class P>
  requires detail::ProfilerFor<P, T> &&
           detail::FeedforwardFor<F, T, typename P::reference_type>
Controller(ControllerConfig<T, Rate>, F, P)
    -> Controller<T, AntiWindup::none, Rate, F, P>;

template <std::floating_point T, OutputRate Rate>
class ControllerBuilder {
 public:
  using config_type = ControllerConfig<T, Rate>;

  explicit constexpr ControllerBuilder(config_type config) noexcept
      : config_(config) {}

  [[nodiscard]] constexpr auto with_pid(PidConfig<T> pid) const noexcept
      -> ControllerBuilder {
    auto next = config_;
    next.pid = pid;
    return ControllerBuilder{next};
  }

  [[nodiscard]] constexpr auto with_output_bounds(
      Range<T> bounds) const noexcept -> ControllerBuilder {
    auto next = config_;
    next.output_bounds = bounds;
    return ControllerBuilder{next};
  }

  [[nodiscard]] constexpr auto with_output_rate(
      RateLimiterConfig<T> rate) const noexcept {
    return ControllerBuilder<T, OutputRate::slew>(
        {config_.pid, config_.output_bounds, rate});
  }

  [[nodiscard]] auto validate() const noexcept -> bool {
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

  template <AntiWindup Aw = AntiWindup::none, class Profiler>
    requires(detail::ProfilerFor<Profiler, T> &&
             !detail::FeedforwardFor<Profiler, T>)
  [[nodiscard]] constexpr auto build(Profiler profiler) const noexcept {
    return Controller<T, Aw, Rate, detail::NoFeedforward, Profiler>{
        config_, std::move(profiler)};
  }

  template <AntiWindup Aw = AntiWindup::none, class Feedforward, class Profiler>
    requires detail::ProfilerFor<Profiler, T> &&
             detail::FeedforwardFor<Feedforward, T,
                                    typename Profiler::reference_type>
  [[nodiscard]] constexpr auto build(Feedforward ff,
                                     Profiler profiler) const noexcept {
    return Controller<T, Aw, Rate, Feedforward, Profiler>{
        config_, std::move(ff), std::move(profiler)};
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
