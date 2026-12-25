# Usage

[Documentation](README.md)

## Choose a component

| Component | Use when |
| --- | --- |
| [Pid](pid.md) | You already supply the reference every update and want only feedback. |
| [Controller](controller.md) | You want a held target, final command constraints, optional feedforward or an owned profiler. |
| [Range, RateLimiter](components.md) | You want to limit a value or its rate of change independently. |
| [LowPassFilter, Differentiator](components.md) | You want to smooth or differentiate a measurement independently. |
| [TrapezoidalProfiler](trapezoidal_profiler.md) | You need a position reference with bounded velocity and acceleration. |

## Standalone PID

```cpp
#include <pidstack/pidstack.hpp>

pidstack::Pid<double, pidstack::AntiWindup::partial_integration> pid{
    {.kp = 2.0, .ki = 0.5}};
pid.reset(0.0, 0.0);
const auto command = pid.update(1.0, 0.2, 0.01, {-1.0, 1.0});
```

The parameters are target, measurement, sampling period (seconds) and
optional command bounds. Supply bounds in command units that reflect the intended actuator limits.
External actuator rejection or additional limiting is not handled automatically.
See the [standalone PID example](../examples/pid.cpp).

## Controller

```cpp
#include <chrono>
#include <pidstack/pidstack.hpp>

using namespace pidstack;

auto controller = controller_builder<double>()
                      .with_pid({.kp = 2.0, .ki = 0.5})
                      .with_output_bounds({-1.0, 1.0})
                      .with_output_rate({.rise_rate = 2.0, .fall_rate = 3.0})
                      .with_anti_windup<AntiWindup::partial_integration>()
                      .build();
controller.reset(0.0, 0.0, 0.0);
controller.set_target(1.0);
const auto command = controller.update(0.2, std::chrono::milliseconds(10));
```

The constructor or builder selects the optional component types at compile
time. Set a goal with `set_target` and call `update(measurement, dt)` each
control cycle. A new goal does not reset the controller. Supply the actual
elapsed time, either in scalar seconds or as a chrono duration.

## Feedforward and reference profiles

Pass a non-throwing callable at construction to compute feedforward, and
optionally pass a configured profiler. The controller owns and advances
these components. A profiler-aware callable directly receives the full generated reference
as `ff(reference, dt)`; without a profiler it receives the scalar target. The controller clips the total
PID plus feedforward command; partial integration considers the same
effective limits.

See [Controller](controller.md#user-defined-feedforward), the
[feedforward and final slew example](../examples/feedforward.cpp), and the
[profiled feedforward example](../examples/profiled_feedforward.cpp).
Reference slew and measurement filtering can be manually composed using
standalone components, as shown in [controller composition](../examples/controller_composition.cpp).
For separate position and velocity loops see [cascade](../examples/cascade.cpp).
Standalone [filters](../examples/filters.cpp), [rate limiter](../examples/rate_limiter.cpp)
and [trapezoidal profile](../examples/trapezoidal_profile.cpp) examples show
how to use the corresponding components independently.

## Initialization and retuning

Configuration values are separate from state. Check untrusted configuration
with the component's `validate` before construction (or a builder's
`validate()` before `build()`). Update numeric settings using
`configure(config)`; it returns false and preserves configuration and
state if the settings are rejected. Call `reset` to explicitly seed the
history from known initial conditions. Do not assume a first update will
automatically prime the state from the current measurement.

Supply finite values, valid configurations, positive finite sampling
periods, and representable intermediate calculations. A saturated output
is not an error. Invalid update inputs violate the contract; pidstack does
not provide a per-cycle error result, actuator watchdog or safety guarantee.

See the [API reference](api.md) for member signatures and component-specific
contracts.
