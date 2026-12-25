# TrapezoidalProfiler

The standalone profiler generates a one-dimensional position reference with
symmetric velocity and acceleration bounds. It is separate from the PID and
Controller, so the caller can choose how to use the position, velocity, and
acceleration (including a user-defined feedforward).

```cpp
#include <chrono>
#include <pidstack/trapezoidal_profiler.hpp>

pidstack::TrapezoidalProfiler profiler{
    pidstack::TrapezoidalProfilerConfig{
        .max_velocity = 1.0, .max_acceleration = 2.0}};
profiler.reset(0.0);
const auto reference = profiler.update(3.0, std::chrono::milliseconds(10));
// reference.position, reference.velocity, reference.acceleration
```

`max_velocity` (position units/s) and `max_acceleration` (position units/s²)
must be finite and strictly positive; both default to 1. The initial
reference is {0, 0, 0}. `reset(position, velocity = 0)` resets the reference and
discards the active plan. Its input velocity must be within the configured
maximum. Reset reports zero acceleration until the next update.

`update(goal, dt)` generates a plan for the new goal from the current reference
position and velocity, or advances the cached plan when the goal is unchanged.
The goal has terminal velocity zero. Under the mathematical model, a
sufficiently long move reaches maximum velocity (trapezoidal velocity
profile); a shorter move has a lower peak (triangular velocity profile).
Analytic constant-acceleration kinematics are evaluated at the elapsed time,
rather than numerically integrating velocity. Compensated elapsed-time
addition limits accumulation error during long profiles with small steps.
A step may span multiple
phases; reaching or passing the terminal time returns exactly {goal, 0, 0}.

With an initial velocity pointing toward a goal inside the stopping distance,
the profile must pass that goal, brake, and reverse before returning.
A goal change does not reset or clamp the reference velocity. The
acceleration can change discontinuously at phase boundaries and retargeting;
the returned value is the instantaneous right-continuous acceleration at the
sample time, not the average over the preceding interval. This is not
a jerk-limited trajectory, and reference constraints do not guarantee plant
motion or safety. The caller must ensure the actuator can follow the profile.

`reference()` reads the last sample without advancing the plan.
`configure(config)` rejects invalid configuration or a maximum velocity
below the magnitude of the current reference velocity; on failure it leaves
configuration, reference, and active plan unchanged. Successful retuning
preserves the reference and invalidates the plan for the next update.
As with the other [components](components.md), the caller provides finite
samples and positive finite time in seconds (or convertible chrono duration),
with representable intermediate distances, velocity/acceleration products,
phase times and elapsed-time increments. Floating-point samples have the
usual rounding error. The compensated update assumes ordinary floating-point
arithmetic without unsafe reassociation (for example, fast-math). Extremely
small steps may repeat the same representable sample.

## Feedforward composition

Pass the profiler to a Controller to let it generate a reference internally.
The [profiled feedforward example](../examples/profiled_feedforward.cpp)
demonstrates this approach. The Controller advances the profiler once per
update and passes the complete generated reference directly to the FF
callable as `ff(ref, dt)` when enabled.

```cpp
pidstack::Controller controller{
    pidstack::ControllerConfig<double>{.pid = {.kp = 2.0}},
    pidstack::TrapezoidalProfiler{pidstack::TrapezoidalProfilerConfig{
        .max_velocity = 1.0, .max_acceleration = 2.0}}};
controller.reset(0.0, 0.0);
controller.set_target(3.0);
const auto command = controller.update(0.1, 0.01);
```

Use a user-defined feedforward to compute a term such as
`kv * velocity + ka * acceleration` in actuator output units. The Controller
accounts for it together with PID in the final output limits and optional
anti-windup. With an owned profiler, do not advance the profiler a second
time. See [Controller](controller.md#optional-reference-profiling) for the
optional reset hooks and reference types. The standalone profiler can also be
advanced explicitly when composing a different control architecture.
