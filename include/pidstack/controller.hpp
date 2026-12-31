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

template <class C>
concept OwnedComponent =
    std::is_object_v<C> && std::is_nothrow_move_constructible_v<C> &&
    std::is_nothrow_destructible_v<C>;

template <class P, class T>
concept ProfilerFor = OwnedComponent<P> && requires(P& p, T x, T dt) {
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
    OwnedComponent<F> &&
    std::is_nothrow_invocable_r_v<
        T, F&, std::conditional_t<std::same_as<R, T>, T, const R&>, T> &&
    ResetHook<F, R>;

template <class P, class T>
concept OptionalProfilerFor = std::same_as<P, NoProfiler> || ProfilerFor<P, T>;

template <class F, class P, class T>
concept CompatibleComponents =
    OptionalProfilerFor<P, T> && (std::same_as<F, NoFeedforward> ||
                                  FeedforwardFor<F, T, ReferenceTypeFor<P, T>>);

template <AntiWindup Aw>
concept SupportedAntiWindup =
    Aw == AntiWindup::none || Aw == AntiWindup::partial_integration;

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
    return update_impl<false>(measurement, dt);
  }

  template <class Rep, class Period>
  auto update(T measurement, std::chrono::duration<Rep, Period> dt) noexcept
      -> T {
    return update(measurement, std::chrono::duration<T>(dt).count());
  }

  // Same preconditions and state transition as update().
  auto update_with_terms(T measurement, T dt) noexcept -> ControlTerms<T> {
    return update_impl<true>(measurement, dt);
  }

  template <class Rep, class Period>
  auto update_with_terms(T measurement,
                         std::chrono::duration<Rep, Period> dt) noexcept
      -> ControlTerms<T> {
    return update_with_terms(measurement, std::chrono::duration<T>(dt).count());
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

  template <bool WithTerms>
  auto update_impl(T measurement, T dt) noexcept
      -> detail::UpdateResult<T, WithTerms> {
    if constexpr (has_profiler) {
      const auto ref = profiler_.update(target_, dt);
      return update_reference<WithTerms>(ref, measurement, dt);
    } else {
      return update_reference<WithTerms>(target_, measurement, dt);
    }
  }

  template <bool WithTerms>
  auto update_reference(const reference_type& ref, T measurement, T dt) noexcept
      -> detail::UpdateResult<T, WithTerms> {
    if constexpr (has_output_slew) {
      const auto effective =
          output_bounds_.constrain(output_rate_.reachable(dt));
      const auto result =
          update_command<WithTerms>(ref, measurement, dt, effective);
      // The amplitude constraint may put the adopted output outside the
      // reachable interval. Do not clamp it into that interval a second time.
      if constexpr (WithTerms)
        output_rate_.reset(result.output);
      else
        output_rate_.reset(result);
      return result;
    } else {
      return update_command<WithTerms>(ref, measurement, dt, output_bounds_);
    }
  }

  template <bool WithTerms>
  auto update_command(const reference_type& ref, T measurement, T dt,
                      Range<T> effective) noexcept
      -> detail::UpdateResult<T, WithTerms> {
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
      return detail::PidAccess::update_with_feedforward<WithTerms>(
          pid_, position, measurement, dt, effective, ff);
    } else if constexpr (WithTerms) {
      return pid_.update_with_terms(position, measurement, dt, effective);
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

template <std::floating_point T, OutputRate Rate,
          AntiWindup Aw = AntiWindup::none,
          class Feedforward = detail::NoFeedforward,
          class Profiler = detail::NoProfiler>
class ControllerBuilder {
  static constexpr bool copyable =
      std::is_nothrow_copy_constructible_v<Feedforward> &&
      std::is_nothrow_copy_constructible_v<Profiler>;
  static constexpr bool compatible =
      detail::CompatibleComponents<Feedforward, Profiler, T>;

  template <std::floating_point U, OutputRate R, AntiWindup A, class F, class P>
  friend class ControllerBuilder;

 public:
  using config_type = ControllerConfig<T, Rate>;

  explicit constexpr ControllerBuilder(config_type config) noexcept
    requires(std::same_as<Feedforward, detail::NoFeedforward> &&
             std::same_as<Profiler, detail::NoProfiler>)
      : config_(config) {}

  [[nodiscard]] constexpr auto with_pid(PidConfig<T> pid) && noexcept
      -> ControllerBuilder {
    config_.pid = pid;
    return std::move(*this);
  }

  [[nodiscard]] constexpr auto with_pid(PidConfig<T> pid) const& noexcept
      -> ControllerBuilder
    requires(copyable)
  {
    return ControllerBuilder(*this).with_pid(pid);
  }

  [[nodiscard]] constexpr auto with_output_bounds(Range<T> bounds) && noexcept
      -> ControllerBuilder {
    config_.output_bounds = bounds;
    return std::move(*this);
  }

  [[nodiscard]] constexpr auto with_output_bounds(
      Range<T> bounds) const& noexcept -> ControllerBuilder
    requires(copyable)
  {
    return ControllerBuilder(*this).with_output_bounds(bounds);
  }

  [[nodiscard]] constexpr auto with_output_rate(
      RateLimiterConfig<T> rate) && noexcept {
    return ControllerBuilder<T, OutputRate::slew, Aw, Feedforward, Profiler>{
        {config_.pid, config_.output_bounds, rate},
        std::move(feedforward_),
        std::move(profiler_)};
  }

  [[nodiscard]] constexpr auto with_output_rate(
      RateLimiterConfig<T> rate) const& noexcept
    requires(copyable)
  {
    return ControllerBuilder(*this).with_output_rate(rate);
  }

  template <AntiWindup Next>
    requires detail::SupportedAntiWindup<Next>
  [[nodiscard]] constexpr auto with_anti_windup() && noexcept {
    return ControllerBuilder<T, Rate, Next, Feedforward, Profiler>{
        config_, std::move(feedforward_), std::move(profiler_)};
  }

  template <AntiWindup Next>
    requires detail::SupportedAntiWindup<Next> && copyable
  [[nodiscard]] constexpr auto with_anti_windup() const& noexcept {
    return ControllerBuilder(*this).template with_anti_windup<Next>();
  }

  // The reference type is determined by the final profiler selection.
  // Check the complete FF/profiler contract at build(), not here.
  template <class F>
    requires detail::OwnedComponent<F>
  [[nodiscard]] constexpr auto with_feedforward(F ff) && noexcept {
    return ControllerBuilder<T, Rate, Aw, F, Profiler>{config_, std::move(ff),
                                                       std::move(profiler_)};
  }

  template <class F>
    requires detail::OwnedComponent<F> && copyable
  [[nodiscard]] constexpr auto with_feedforward(F ff) const& noexcept {
    return ControllerBuilder(*this).with_feedforward(std::move(ff));
  }

  template <class P>
    requires detail::ProfilerFor<P, T>
  [[nodiscard]] constexpr auto with_profiler(P profiler) && noexcept {
    return ControllerBuilder<T, Rate, Aw, Feedforward, P>{
        config_, std::move(feedforward_), std::move(profiler)};
  }

  template <class P>
    requires detail::ProfilerFor<P, T> && copyable
  [[nodiscard]] constexpr auto with_profiler(P profiler) const& noexcept {
    return ControllerBuilder(*this).with_profiler(std::move(profiler));
  }

  [[nodiscard]] auto validate() const noexcept -> bool {
    // Numeric validity is independent of optional FF and profiler types.
    return Controller<T, Aw, Rate>::validate(config_);
  }

  // Precondition: validate() is true.
  [[nodiscard]] constexpr auto build() && noexcept
    requires(compatible)
  {
    using C = Controller<T, Aw, Rate, Feedforward, Profiler>;
    if constexpr (std::same_as<Feedforward, detail::NoFeedforward>) {
      if constexpr (std::same_as<Profiler, detail::NoProfiler>)
        return C{config_};
      else
        return C{config_, std::move(profiler_)};
    } else if constexpr (std::same_as<Profiler, detail::NoProfiler>) {
      return C{config_, std::move(feedforward_)};
    } else {
      return C{config_, std::move(feedforward_), std::move(profiler_)};
    }
  }

  [[nodiscard]] constexpr auto build() const& noexcept
    requires(compatible && copyable)
  {
    return ControllerBuilder(*this).build();
  }

 private:
  constexpr ControllerBuilder(config_type config, Feedforward&& ff,
                              Profiler&& profiler) noexcept
      : config_(config),
        feedforward_(std::move(ff)),
        profiler_(std::move(profiler)) {}

  config_type config_;
  [[no_unique_address]] Feedforward feedforward_;
  [[no_unique_address]] Profiler profiler_;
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
