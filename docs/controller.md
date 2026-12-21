# Controller

`Controller<T, Aw, LimitOutputRate>` stores a scalar target and composes the
standalone PID with output constraints. This first slice uses direct reference
and measurement. Reference slew, measurement filtering, feedforward, and
Builder are not implemented here.

```cpp
#include <pidstack/controller.hpp>

pidstack::Controller<double, pidstack::AntiWindup::partial_integration, true>
    controller({.pid = {.kp = 2.0, .ki = 0.5},
                .output_bounds = {-1.0, 1.0},
                .output_rate = {.rise_rate = 2.0, .fall_rate = 3.0}});
controller.set_target(0.5);
const auto output = controller.update(0.1, 0.01);
```

With no output-rate component (the default), the bounds alone apply. Bounds
default to unbounded. In the example, the two rates are in output units per
second. When rate limiting is enabled its default rates are zero, so explicitly
set rates to permit motion. If the amplitude and rate intervals are disjoint,
the nearest amplitude endpoint wins. The next rate interval starts at the
command actually returned. Partial Integration and final clipping use the
same effective interval.

`config()` returns a copy. Use `validate(config)` before construction with
external settings, or `configure(config)` to reject invalid changes without
altering state or settings. Valid configuration does not silently rewrite
the previous output. The initial target, measurement and output history are
zero. `reset(target, measurement, previous_output)` seeds these histories and
clears PID integral and derivative state. When rate limiting is disabled,
the last reset argument has no effect.

Supply positive finite time in seconds or a chrono duration, finite samples,
valid settings and representable arithmetic, as for the standalone PID.
