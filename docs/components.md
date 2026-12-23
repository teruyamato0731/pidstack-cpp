# Basic components

Include `<pidstack/pidstack.hpp>` or individual component headers. The
standalone components are C++20 header-only templates constrained to
`std::floating_point` (`float` and `double` are tested). The library itself
requires no allocation, exceptions, RTTI, or external dependencies.

## Shared contract

Configuration is an independent value type exposed as `config_type`.
`config()` returns a copy; `configure(config)` validates before changing
configuration and rejects invalid settings without changing configuration or
state. Constructors require valid configuration; use `validate(config)`
before construction when configuration is untrusted. State is zero-initialized,
`reset(...)` explicitly sets finite history and retuning preserves state.

All `update` inputs and prior states must be finite. Time-dependent operations
require a positive, finite `dt` in **seconds**, including each value after
conversion of a `std::chrono::duration` into `std::chrono::duration<T>`.
Required intermediate expressions and final results must be representable.
Violating a precondition is a caller error; no per-cycle error type, exception,
automatic correction, or implicit first-update initialization is provided.
`reset` arguments must also be finite. For a limiter, the computed rate
products and interval endpoints must be finite and representable.

## Range

`Range<T>{lower, upper}` describes a closed interval; equal endpoints form a
valid point interval. `validate()` rejects reversed bounds, NaN, and
intervals containing no finite value. `-infinity` is valid only as a lower
endpoint, and `+infinity` only as an upper endpoint. The default range
`[-infinity, +infinity]` is valid. `clamp(value)` expects a valid interval
and finite value.

`amplitude.constrain(other)` **is not set intersection**. It clamps both
endpoints of `other` into `amplitude`, including valid infinite endpoints. If the intervals overlap it produces
their intersection. If they do not, it produces the nearer amplitude endpoint
as a point interval. Both source intervals must be valid. This is the intended
amplitude-priority behavior for subsequent controller integration.

## LowPassFilter

`LowPassFilterConfig<T>{tau}` requires finite `tau >= 0` in seconds.
Backward Euler computes `alpha = dt / (tau + dt)` and
`y = (1 - alpha) * previous + alpha * input`. The implementation uses a
scaled smaller coefficient and switches the argument order of `std::lerp` to
reduce avoidable overflow and cancellation, including weights rounded to one.
`tau=0` copies input directly into output state. `reset(y)` sets initial
output and `configure` preserves it; a later positive `tau` does not resurrect
an earlier state.

## Differentiator

`DifferentiatorConfig<T>{tau}` requires finite `tau >= 0` seconds.
Backward Euler computes
`q = (tau * previous_q + input - previous_input) / (tau + dt)`.
At `tau=0`, it is the difference quotient `delta / dt`. For positive
`tau`, the implementation scales the denominator and avoids first calculating
`delta/dt`. The input difference itself must be representable.
`reset(previous_input, initial_derivative = 0)` initializes both histories.
Default history is zero; an initial sample other than zero will be differentiated
against zero unless reset is called. Retuning across `tau=0` preserves history.

## RateLimiter

`RateLimiterConfig<T>{rise_rate, fall_rate}` requires finite, nonnegative
rates in output units per second. Use `RateLimiterConfig<T>::symmetric(rate)`
for identical directions. Zero prohibits change in that numeric direction;
infinite rates are not accepted. Given the last adopted value `p`,
`reachable(dt)` returns
`[p - fall_rate * dt, p + rise_rate * dt]` without changing history.
`update(goal, dt)` clamps to this range and saves the **adopted** value.
`reset(previous_output)` explicitly replaces history. Positive/negative
direction is not the same as acceleration/deceleration. The bounds query
does not commit an output. See the [Controller guide](controller.md) for
integrated output constraints and a standalone reference-slew example.

## TrapezoidalProfiler

The [standalone trapezoidal profiler](trapezoidal_profiler.md) generates an
analytic acceleration-/velocity-limited position, velocity and acceleration
reference with zero terminal velocity.

## Example

```cpp
#include <pidstack/pidstack.hpp>
#include <chrono>

pidstack::LowPassFilter<double> filter({0.1});
pidstack::Differentiator<double> derivative({0.05});
pidstack::RateLimiter<double> limiter(
    pidstack::RateLimiterConfig<double>::symmetric(2.0));

filter.reset(1.0);
derivative.reset(1.0);
limiter.reset(0.0);

const auto dt = std::chrono::milliseconds(10);
const double smoothed = filter.update(1.5, dt);
const double speed = derivative.update(smoothed, dt);
const double commanded = limiter.update(speed, dt);
```

See also the [standalone PID guide](pid.md) and the
[Controller guide](controller.md).
