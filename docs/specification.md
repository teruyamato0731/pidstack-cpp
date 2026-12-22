# Initial specification

This specification defines the intended behavior of the initial release. C++ type names, signatures, parameter ordering, and Builder details remain **provisional**. Basic components are implemented as described in the [component guide](components.md). The [standalone PID](pid.md) is implemented; the initial [Controller](controller.md) implements target holding and final output constraints, with fluent and bulk configuration.

## Scope and design

- C++20, header-only, no external runtime dependencies, heap allocation, exceptions or RTTI required. Numeric value types are constrained by `std::floating_point`, with `float` and `double` as primary supported/tested types.
- Standalone processing components are primary; the combined Controller composes the same implementations, without duplicate mathematical kernels, virtual hierarchies or a general graph engine.
- Algorithm/optional component choices are compile-time; numerical configuration may change at run time. Concepts and `if constexpr` can express actual constraints, but no generic extension abstraction is prescribed prematurely.
- No built-in timing, operating-system, device, communication or ROS dependency. The caller supplies sampling intervals and handles real-world safety.

## Numerical behavior (planned)

- Position-form, parallel 2-degree-of-freedom PID. Error `e = r - y`; proportional term `P = Kp (beta*r - y)`. Default `beta = gamma = 1`; `beta = 1, gamma = 0` represents PI-D, and `beta = gamma = 0` represents I-PD.
- Backward-Euler integrator: stored term already contains gain, with natural increment `delta_I = Ki*e*dt`. Changing between nonzero `Ki` values keeps the stored integral; setting `Ki = 0` clears it; re-enabling starts at zero. Separate integral clamps are not required initially.
- Backward-Euler filtered derivative: compute changes in reference and measurement separately, `delta_v = gamma*(r_k - r_prev) - (y_k - y_prev)`; `q_k = (tau_d*q_prev + delta_v)/(tau_d + dt)`; `D = Kd*q_k`. `tau_d = 0` gives unfiltered differences; `q` remains gain-free. `Kd = 0` suppresses output but **does not stop** updating `q`. Changing `tau_d` preserves derivative state; changing `gamma` must not manufacture a kick from reweighting a stored reference sample.
- LPF: backward-Euler `out_k = out_prev + dt/(tau + dt)*(in_k - out_prev)`; `tau = 0` passes input through, and retuning preserves the stored output.
- Variable per-call `dt` is expressed in seconds; `std::chrono::duration` inputs are converted to floating-point seconds. Positive finite `dt` is a precondition.
- Range limiting and asymmetric slew limiting accept nonnegative rise/fall rates; zero forbids movement in that direction. Symmetric configuration is permitted. Reference and output slew limiting share mathematical behavior.
- Anti-windup selections initially are None and Partial Integration (static selection). Partial Integration admits only the part of the natural integral increment that does not worsen saturation, including relief from existing saturation; it must consider **P + I + D + FF** and the final effective output interval. No I term means no integral/AW state updates.
- Let amplitude interval be `A = [min,max]` and slew-reachable interval from last **adopted** command `p` be `S = [p - fall_rate*dt, p + rise_rate*dt]`. Form the effective interval by clamping each bound of `S` into `A`; this equals the intersection when nonempty and yields a point in `A` when disjoint. **Amplitude takes priority** over slew when the intervals cannot overlap. Use the same effective interval for AW and the final command. Configuration changes do not silently rewrite `p`; the next update applies them. An overshoot of rate limits after reconfiguration can therefore be normal.
- The effective actuator command and the internally adopted command must be distinguished where they differ. Outside-the-library limiting, output LPF coupling and actual actuator acceptance are not covered by the initial AW contract.

## Controller, configuration and lifecycle (planned)

- A PID component is usable independently with an update shape equivalent to `update(target, measurement, dt)`. The composed Controller retains its scalar target, set separately (`set_target(target)`), then updates from measurement and `dt`; setting an identical target does not reset the reference generator. A target-bearing Controller update overload is not required initially.
- Controller requires PID. Optional roles are reference Direct/Slew, measurement Direct/LPF, constructor-registered user-defined feedforward, and final amplitude/slew constraints; output LPF is a standalone manual composition, not a required integrated role.
- FF's mathematical model is defined by the user, with concrete component type selected during construction and numeric coefficients potentially configurable at runtime. Generated reference data from the current cycle may be passed to FF; nonexistent derivatives must not be fabricated as zeros. No per-update FF scalar or callback API is planned. Without FF, the term is zero and optional work is eliminated.
- Each component has a configuration value type, and the Controller offers both fluent and bulk configuration/Builder styles using shared validation and construction. `config()` returns by value; `configure(config)` validates as one transaction and returns `bool`, leaving **configuration and state unchanged** upon rejection. A non-mutating `validate`/`check` equivalent shares validation. Names and precise signatures are provisional; setters or mutable configuration references are not required.
- Default construction initializes state to zero. Explicit `reset` can establish target, measurement and necessary output histories; PID integral and derivative state reset to zero while difference histories use provided samples. LPF and rate limiter support an explicit initial value. There is no automatic first-sample priming flag. State snapshots, bumpless transfer and arbitrary state injection are deferred.
- `update` and `build` use documented **preconditions**, not a required recoverable error status: finite inputs, positive finite `dt`, valid configuration/state, and intermediate computations representable as finite numbers. Valid saturation is **not** an error. Normal update returns a numeric output directly, without mandatory full-state validation/copy, status branching or `abort`. On contract violation, neither a valid output nor unchanged state is promised. Callers own input validation, watchdogs, fault handling, and actuator safety. `noexcept` does not imply input safety.
- Optional compile-time diagnostics should have no diagnostics-only state or work when disabled; exact data fields/API will be decided with implementation. ROS publishing, when needed, belongs outside the library.

## Deferred / not mandated for initial release

- Static P/PI/PD pruning, external derivative input and Back Calculation AW are candidates, **not** prerequisites. In particular there is no mandatory checked/abort execution path or forced derivative reset when `Kd = 0`.
- General online trapezoidal/S-curve profiles, higher-order filters, gain scheduling, angle processing, disturbance estimation, runtime component switching, full arbitrary connection graphs, generic public custom-component contracts, cross-type state migration and Rust/Python/Wasm UI are deferred.
