# Controller

`Controller<T, Aw, OutputRate, Feedforward, Profiler>` stores a scalar goal and
composes the standalone PID with amplitude limits, optional output slew,
optional user-defined feedforward, and an optional reference profiler. The built-in rate modes are
`OutputRate::none` and `OutputRate::slew`. Reference slew and measurement filtering can also be composed from standalone
components.

Use either a bulk configuration or a fluent builder. Bulk configuration
specifies the mode in `ControllerConfig<T, OutputRate>`; the default
`ControllerConfig<T>` has no `output_rate` member. In the fluent builder,
`with_output_rate` selects the slew mode at compile time. There is no separate
enable flag and no user-defined slew-policy contract.

```cpp
#include <pidstack/controller.hpp>

using namespace pidstack;
constexpr ControllerConfig<double, OutputRate::slew> config{
    .pid = {.kp = 2.0, .ki = 0.5},
    .output_bounds = {-1.0, 1.0},
    .output_rate = {.rise_rate = 2.0, .fall_rate = 3.0},
};
auto controller =
    controller_builder(config)
        .with_anti_windup<AntiWindup::partial_integration>()
        .build();
controller.set_target(0.5);
const auto output = controller.update(0.1, 0.01);
```

For the default anti-windup mode (`AntiWindup::none`), direct construction
deduces the scalar type and output rate mode from the configuration. You
do not repeat the mode in the `Controller` type:

```cpp
Controller basic{ControllerConfig<double>{.pid = {.kp = 2.0}}};
Controller with_slew{config};  // Deduces double and OutputRate::slew.
```

Use the builder's `with_anti_windup<AntiWindup::partial_integration>()` to select
partial integration without repeating the output rate mode. The same
configuration can also be built fluently:

```cpp
auto controller = controller_builder<double>()
                      .with_pid({.kp = 2.0, .ki = 0.5})
                      .with_output_bounds({-1.0, 1.0})
                      .with_output_rate({.rise_rate = 2.0, .fall_rate = 3.0})
                      .with_anti_windup<AntiWindup::partial_integration>()
                      .build();
```

With no slew limit, `ControllerConfig<double>{.pid = {.kp = 2.0}}` is enough.
Bounds default to unbounded. In slew mode, rates are in output units per
second; zero forbids motion in that direction. Specify nonzero rates for the
directions in which the controller should be able to move. If the amplitude
and rate intervals are disjoint, the nearest amplitude endpoint wins. The
next rate interval starts at the command actually returned. Partial
Integration and final clipping use the same effective interval.

Call the builder's `validate()` before `build()` if numeric settings come
from an untrusted input. Direct construction has the same validity
precondition. `config()` returns a copy of the same type; `configure(config)`
changes numbers without changing which components are present. Invalid
changes leave state and settings intact. Valid reconfiguration does not
silently rewrite the previous output. `reset(target, measurement,
previous_output)` seeds histories and clears PID integral and derivative.
When rate limiting is absent, the last argument has no effect.

Supply positive finite time in seconds or a chrono duration, finite samples,
valid settings and representable arithmetic, as for the standalone PID.

For tuning or telemetry, request actual control terms instead of only the
command:

```cpp
const auto terms = controller.update_with_terms(0.1, 0.01);
// Send terms.output to the actuator; log other terms if desired.
```

This advances the controller exactly once. See
[Control terms](numerical-contract.md#control-terms) for how to interpret
the integral, FF, unclamped output and effective bounds.

## User-defined feedforward

Supply a callable when constructing a controller. The controller owns the
callable by value, and its concrete type is deduced from the argument. It
invokes the callable exactly once per update as `ff(reference, dt)`, with the
held scalar target without a profiler, or the profiler-generated reference
with one. The period is in seconds (also when using chrono).
It accepts a functor, lambda, or function pointer whose invocation and
conversion to the controller's scalar type are non-throwing. The callable
must be nothrow move-constructible and destructible; it need not be default
constructible or copyable. The caller is responsible for the validity,
finite output and side effects of the callable.

```cpp
struct VelocityFF {
    double kv = 1.0;
    double ka = 0.1;
    double acceleration = 0.0;

    auto operator()(double target, double /*dt*/) const noexcept -> double {
        return kv * target + ka * acceleration;
    }
};

Controller controller{config, VelocityFF{}};
controller.feedforward().acceleration = 2.0;
controller.set_target(1.5);
const auto u = controller.update(1.0, 0.01);
```

To select anti-windup, use
`controller_builder(config).with_anti_windup<AntiWindup::partial_integration>().with_feedforward(VelocityFF{}).build()`.
The mutable and const `feedforward()` overloads expose the owned callable.
This enables explicit changes to coefficients and state without type
erasure or library-managed allocation. Numeric `config()` and `configure()` do not include or change the callable.
If it provides `void reset(const reference_type&) noexcept`, Controller calls
it with the initial reference on reset; otherwise it calls an available
`void reset() noexcept`. If neither is available, the callable's state is
untouched. The selected hook must be non-throwing and return void. There is no required reset method or runtime
callable replacement across different concrete types.

Amplitude and slew constrain the **total** PID + FF output. The shared PID kernel includes FF in its Partial Integration decision
before clipping the total to the effective interval and storing it as the
adopted slew origin. Adding FF directly rather than shifting the interval
also avoids collapsing narrow bounds when FF is large. A finite FF and
representable intermediate arithmetic are preconditions. No observation is supplied to FF;
additional externally generated reference data can be updated on the
functor. When no callable is supplied, the existing Controller API and
PID-only update path are unchanged, with no FF computation or allocation.

## Optional reference profiling

Pass a configured [TrapezoidalProfiler](trapezoidal_profiler.md) as an owned
component, with or without feedforward. The target holds the terminal goal;
every update advances the profiler exactly once. PID receives the scalar
position, while FF receives the complete reference.

```cpp
#include <pidstack/pidstack.hpp>

using namespace pidstack;

struct MotionFF {
    auto operator()(const ProfileReference<double>& ref,
                    double /*dt*/) const noexcept -> double {
        return 0.5 * ref.velocity + 0.125 * ref.acceleration;
    }
};

Controller controller{
    ControllerConfig<double>{.pid = {.kp = 2.0}},
    MotionFF{},
    TrapezoidalProfiler{TrapezoidalProfilerConfig{
        .max_velocity = 1.0, .max_acceleration = 2.0}},
};
controller.reset(0.0, 0.0);
controller.set_target(1.5);
const auto output = controller.update(0.1, 0.01);
```

Without FF use `Controller{config, profiler}`, or select components explicitly
with the named builder:

```cpp
auto controller = controller_builder<double>()
                      .with_pid({.kp = 2.0})
                      .with_profiler(TrapezoidalProfiler{
                          TrapezoidalProfilerConfig<double>{1.0, 2.0}})
                      .with_feedforward(MotionFF{})
                      .with_anti_windup<AntiWindup::partial_integration>()
                      .build();
```

Selections may be made in any order. The FF callable and profiler are owned
by value, and their compatibility is checked at `build()` so a profiler-aware
FF can be selected before or after the profiler. Numeric `validate()` checks
only the configuration. Named methods and `build()` consume temporary
builders, or copy a named builder when its components are nothrow copyable.
For a named builder owning move-only components, use `std::move(builder)`
to continue configuration or build. The final Controller type and update
behavior are independent of selection order.
The optional profiler has no configuration member in `ControllerConfig`.
Use `controller.profiler()` to inspect its current reference or configure
its limits; it is not necessary to advance it manually. Its validity and
representability preconditions still apply.

A custom profiler must be a nothrow move-constructible and destructible
object exposing a `reference_type` with a scalar `position` of type `T`,
`update(T goal, T dt) noexcept` and const `reference() noexcept` returning
that type by value, and `void reset(T position, T velocity) noexcept`.
The Controller exposes its `reference_type`: `T` without a profiler or
the profiler's `reference_type` with one. The reference type need not be
`ProfileReference<T>`; only `position` is required by PID. FF must be callable
with the generated reference (by const reference or by value if copying is
non-throwing) and the period. Incompatible FF and profiler types are rejected
at compile time.

### Migrating from v0.1.0

Move optional component selections out of the final `build` call:

```cpp
// v0.1.0
auto controller = controller_builder(config)
                      .build<AntiWindup::partial_integration>(ff, profiler);

// Named builder (v0.2 API)
auto controller = controller_builder(config)
                      .with_anti_windup<AntiWindup::partial_integration>()
                      .with_feedforward(ff)
                      .with_profiler(profiler)
                      .build();
```


Profiled FF no longer receives a scalar position through its call operator
and no longer uses a `set_reference(ref)` hook. Combine both operations into a
single `operator()(const reference_type& ref, T dt)`. Use `ref.position` if
the previous FF needed only position. Move any initialization from the
old hook into the optional typed `reset(ref)` hook. Scalar, unprofiled
FF calls and no-argument reset hooks remain supported.

With a profiler, `reset(goal, measurement, previous_output)` seeds the
profile at the measurement with zero velocity and resets PID's reference
history to that position; use the four-argument overload to supply a
nonzero initial reference velocity. The velocity must satisfy the
profiler's reset preconditions. The profile is seeded first, then PID and the optional FF reset hook
receive the initial reference. Changing the target
does not reset PID or FF. Without a profiler the scalar-target reset and
update paths are unchanged (aside from the optional FF reset hook), and no
profile policy state or computation is required.

The [profiled feedforward example](../examples/profiled_feedforward.cpp)
demonstrates this integration with amplitude clipping.

## Composing the input stages

Reference slew and measurement filtering can already be used without more
Controller modes. Feed the requested target through a standalone
`RateLimiter`, feed the measured sample through a standalone
`LowPassFilter`, and pass the results to `set_target` and `update`
respectively. Use the same `dt` for all three and seed the histories with
consistent initial values. Reference slew limits how fast the reference
moves; it is independent of any slew limit on the final command.

The [runnable composition example](../examples/controller_composition.cpp)
uses a P-only controller and a separate amplitude limit. The example also
runs in CTest, or can be built directly without CMake or GoogleTest:

```sh
c++ -std=c++20 -Iinclude examples/controller_composition.cpp -o controller-example
./controller-example
```

## Position–velocity cascade with feedforward

The outer position loop can return a bounded velocity setpoint for a
standalone inner velocity PID. For two loops updated at the same rate,
update the outer loop first and the inner loop once with the same `dt`.
If their rates differ, keep a held setpoint and pass each loop its actual
update period.

Feedforward may also be computed externally with a standalone PID.
A velocity feedforward `ff = kv * target_velocity` has actuator-output units.
When adding it to a PID with Partial Integration, shift the inner PID's
bounds to `[lower - ff, upper - ff]` before updating, then add `ff` to the
feedback result and clamp to the actual actuator limits. For finite,
representable arithmetic this accounts for feedforward in the integration
decision; clamping only after adding feedforward would hide that saturation
from the PID. This example uses amplitude limits only; it does not address
actuator tracking error or output slew. Limits must represent actual
command units, and sensor samples and histories must be initialized
consistently.

The [runnable cascade example](../examples/cascade.cpp) uses an outer P-only
position controller, inner PI with Partial Integration, and external
velocity feedforward. The first two commands hit the amplitude limit,
after which the command follows the changing setpoint without accumulated
integral in the saturated direction. CTest also runs the example when testing is enabled. Both examples can be built without GoogleTest using the standalone examples option:

```sh
cmake -S . -B build/examples -DBUILD_TESTING=OFF -DPIDSTACK_BUILD_EXAMPLES=ON
cmake --build build/examples --parallel
./build/examples/examples/pidstack_cascade
```

```sh
c++ -std=c++20 -Iinclude examples/cascade.cpp -o cascade-example
./cascade-example
```
