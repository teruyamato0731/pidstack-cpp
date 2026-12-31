# Standalone PID

Include `<pidstack/pid.hpp>` or `<pidstack/pidstack.hpp>`. `Pid<T>` is a
position-form, parallel two-degree-of-freedom PID. Gains and setpoint weights
must be finite; signs are not restricted. The derivative time constant
`tau_d` is finite and nonnegative. It is in seconds.

```cpp
pidstack::Pid<double, pidstack::AntiWindup::partial_integration> pid(
    {.kp = 2.0, .ki = 0.5, .kd = 0.1, .tau_d = 0.02});
pid.reset(1.0, 0.0);  // Previous target and measurement.
const auto output = pid.update(1.0, 0.1, 0.01, {-1.0, 1.0});
```

- `P = kp * (beta * target - measurement)`. The defaults `beta = gamma = 1`
  give ordinary PID weighting; `gamma = 0` avoids differentiating setpoint
  changes, and `beta = gamma = 0` gives I-PD weights.
- Backward Euler accumulates `ki * (target - measurement) * dt` in the
  gain-applied integral term. Nonzero-to-nonzero gain changes preserve this
  term. Setting `ki = 0` clears it.
- The filtered derivative receives `gamma * (target - previous_target) -
  (measurement - previous_measurement)`. It keeps updating at `kd = 0`;
  retuning `gamma` or `tau_d` preserves its history. Zero `tau_d` gives
  an unfiltered difference quotient.
- Optional output bounds clip the returned command. With the default
  `AntiWindup::none`, they do not affect the integral. With
  `partial_integration`, only the portion of the natural integral increment
  that does not worsen saturation is applied. The selected bounds may be a
  point or unbounded, and are used for both anti-windup and the final command.
  The [Controller](controller.md) supports feedforward directly and includes it
  in the saturation and partial-integration decision.

Inputs must be finite, bounds valid, and intermediate computations
representable. Pass a positive finite `dt` in seconds or a chrono duration
that converts to one. Construction requires a valid config; `configure`
rejects invalid settings without changing configuration or state.
`reset(target, measurement)` clears integral and derivative state and sets
the previous samples. Default state is zero, with no special first update.

For tuning and logging, call `update_with_terms` instead of `update` to
obtain [ControlTerms](numerical-contract.md#control-terms), including the
actual P/I/D contributions, pre-clipping total, adopted output and bounds.
