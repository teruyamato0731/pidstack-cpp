# API reference

[Documentation](README.md)

Include `<pidstack/pidstack.hpp>` for the public types, or the individual
headers linked below. All numeric component types are constrained by
`std::floating_point`; float and double are the primary tested types.

## Components and configuration

| Type | Configuration | Header | Detailed contract |
| --- | --- | --- | --- |
| `Range<T>` | lower, upper | [range.hpp](../include/pidstack/range.hpp) | [Range](components.md#range) |
| `LowPassFilter<T>` | `LowPassFilterConfig<T>` | [low_pass_filter.hpp](../include/pidstack/low_pass_filter.hpp) | [LowPassFilter](components.md#lowpassfilter) |
| `Differentiator<T>` | `DifferentiatorConfig<T>` | [differentiator.hpp](../include/pidstack/differentiator.hpp) | [Differentiator](components.md#differentiator) |
| `RateLimiter<T>` | `RateLimiterConfig<T>` | [rate_limiter.hpp](../include/pidstack/rate_limiter.hpp) | [RateLimiter](components.md#ratelimiter) |
| `ControlTerms<T>` | returned diagnostics | [pid.hpp](../include/pidstack/pid.hpp) | [Control terms](numerical-contract.md#control-terms) |
| `Pid<T, Aw>` | `PidConfig<T>` | [pid.hpp](../include/pidstack/pid.hpp) | [PID](pid.md) |
| `TrapezoidalProfiler<T>` | `TrapezoidalProfilerConfig<T>` | [trapezoidal_profiler.hpp](../include/pidstack/trapezoidal_profiler.hpp) | [Profiler](trapezoidal_profiler.md) |
| `Controller<T, Aw, Rate, FF, Profiler>` | `ControllerConfig<T, Rate>` | [controller.hpp](../include/pidstack/controller.hpp) | [Controller](controller.md) |

## Update operations

The principal member functions are summarized below (scalar-time overloads,
with qualifiers omitted for clarity). Time-dependent updates also accept
`std::chrono::duration`.

```cpp
// Range<T>
auto clamp(T value) const -> T;
auto constrain(Range<T> other) const -> Range<T>;

// LowPassFilter<T>, Differentiator<T>
auto update(T input, T dt) -> T;

// RateLimiter<T>
auto reachable(T dt) const -> Range<T>;
auto update(T goal, T dt) -> T;

// Pid<T, Aw>
auto update(T target, T measurement, T dt, Range<T> bounds = {}) -> T;
auto update_with_terms(T target, T measurement, T dt, Range<T> bounds = {})
    -> ControlTerms<T>;

// TrapezoidalProfiler<T>
auto update(T goal, T dt) -> ProfileReference<T>;
auto reference() const -> ProfileReference<T>;

// Controller<T, ...>
// reference_type = T or Profiler::reference_type
void set_target(T target);
auto update(T measurement, T dt) -> T;
auto update_with_terms(T measurement, T dt) -> ControlTerms<T>;
```

## Configuration and state

The stateful types expose `config_type`, construction from configuration,
`validate(config)`, `config()`, `configure(config)` and component-specific
`reset(...)` operations. See the [numerical contract](numerical-contract.md), [shared contract](components.md#shared-contract)
and individual pages above for required inputs and state-retention rules.

`AntiWindup::none` is the default; select
`AntiWindup::partial_integration` at compile time. Controller's
`OutputRate::none` and `OutputRate::slew` select final output rate limiting.
The named `controller_builder<T>()` or `controller_builder(config)` supports
the following fluent selections (qualifiers and constraints omitted):

```cpp
auto with_pid(PidConfig<T> pid)
    -> ControllerBuilder<T, Rate, Aw, FF, Profiler>;
auto with_output_bounds(Range<T> bounds)
    -> ControllerBuilder<T, Rate, Aw, FF, Profiler>;
auto with_output_rate(RateLimiterConfig<T> rate)
    -> ControllerBuilder<T, OutputRate::slew, Aw, FF, Profiler>;
template <AntiWindup Next>
auto with_anti_windup() -> ControllerBuilder<T, Rate, Next, FF, Profiler>;
template <class F>
auto with_feedforward(F ff) -> ControllerBuilder<T, Rate, Aw, F, Profiler>;
template <class P>
auto with_profiler(P profiler) -> ControllerBuilder<T, Rate, Aw, FF, P>;
auto validate() const -> bool;
auto build() -> Controller<T, Aw, Rate, FF, Profiler>;
```

The resulting Controller exposes optional `feedforward()` and `profiler()`
accessors when those components are present.
The controller exposes `reference_type` as `T` without profiling and the
profiler's reference type otherwise. FF is invoked as `ff(reference, dt)`.
See the [Controller guide](controller.md) for deduction, ownership and hook
constraints.
