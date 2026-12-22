# Controller

`Controller<T, Aw, OutputRate>` stores a scalar target and composes the
standalone PID with amplitude limits and (optionally) output slew. The
built-in rate modes are `OutputRate::none` and `OutputRate::slew`. Reference
slew, measurement filtering, and feedforward are not implemented here.

Use either a bulk configuration or a fluent builder. Supplying a
`RateLimiterConfig` selects the slew mode at compile time; omitting it selects
`none`. There is no separate enable flag and no user-defined slew-policy
contract.

```cpp
#include <pidstack/controller.hpp>

using namespace pidstack;
constexpr auto config = ControllerConfig{
    .pid = PidConfig<double>{.kp = 2.0, .ki = 0.5},
    .output_bounds = Range<double>{-1.0, 1.0},
    .output_rate = RateLimiterConfig<double>{.rise_rate = 2.0, .fall_rate = 3.0},
};
auto controller =
    controller_builder(config).build<AntiWindup::partial_integration>();
controller.set_target(0.5);
const auto output = controller.update(0.1, 0.01);
```

The same configuration can be built fluently:

```cpp
auto controller = controller_builder<double>()
                      .with_pid({.kp = 2.0, .ki = 0.5})
                      .with_output_bounds({-1.0, 1.0})
                      .with_output_rate({.rise_rate = 2.0, .fall_rate = 3.0})
                      .build<AntiWindup::partial_integration>();
```

Bounds default to unbounded. Explicitly requested slew rates are in output
units per second; zero forbids motion in that direction. If the amplitude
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
