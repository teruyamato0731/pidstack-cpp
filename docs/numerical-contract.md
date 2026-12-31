# Numerical contract

[Documentation](README.md)

This page describes the behavior of the implemented control algorithms.
For configuration types and signatures, see the [API reference](api.md).

## General preconditions

- Numeric component types satisfy `std::floating_point`; float and double are
  the primary tested types.
- All inputs and previous states must be finite. Time-dependent operations
  require a positive, finite sampling period in seconds, including after
  conversion from a chrono duration.
- Intermediate arithmetic and returned results must be representable.
  Valid output saturation is not an error.
- Construction and builder `build()` require valid configuration.
  `configure(config)` rejects invalid settings without changing
  configuration or state. It does not validate future samples.
- The algorithms assume ordinary floating-point arithmetic. In particular,
  unsafe reassociation can defeat the profiler's compensated time update.
  Finite-precision rounding applies to all equations below.

Per-cycle precondition violations do not promise a valid output or
unchanged state. No hardware timing, fault handling, actuator acceptance or
physical safety is guaranteed by the library.

## PID

The parallel position-form PID uses two-degree-of-freedom setpoint weights.
Given reference $r_k$, measurement $y_k$, sampling period $\Delta t$ and
gains $K_p,K_i,K_d$:

$$
e_k=r_k-y_k,\qquad P_k=K_p(\beta r_k-y_k)
$$

The filtered derivative operates on changes in the reference and
measurement, rather than differentiating a stored weighted error:

$$
\delta_k=\gamma(r_k-r_{k-1})-(y_k-y_{k-1})
$$

$$
q_k=\frac{\tau_d q_{k-1}+\delta_k}{\tau_d+\Delta t},
\qquad D_k=K_d q_k
$$

The natural backward-Euler integral increment is

$$
\Delta I_k=K_i e_k \Delta t
$$

and the stored integral already includes the integral gain. With no
anti-windup, $I_k=I_{k-1}+\Delta I_k$ even if the command saturates.

The default weights are $\beta=\gamma=1$. Setting $\gamma=0$ gives
derivative on measurement (PI-D); $\beta=\gamma=0$ gives I-PD. Zero
$\tau_d$ gives the unfiltered derivative. Derivative history is maintained
even when $K_d=0$; a zero proportional gain skips the proportional
calculation. Changing nonzero integral gain preserves the stored
gain-applied term; configuring $K_i=0$ clears it. Changing derivative
time constant or setpoint weight preserves the difference history.

The standalone PID has no feedforward argument. Controller supplies
feedforward internally using the same PID and anti-windup kernel.

## Output constraints and partial integration

`Range<T>` is a closed interval $A=[a,b]$. Its default is unbounded;
equal finite endpoints are valid. Infinite endpoints may only be the
appropriate lower or upper bound. A standalone amplitude limit uses the
clamp operation

$$
\mathrm{clamp}_{A}(x)=\min(\max(x,a),b).
$$

When Controller has output slew enabled, the previous adopted command $p$
and finite nonnegative fall/rise rates $v_-,v_+$ define the reachable
interval

$$
S=[p-v_-\Delta t,\ p+v_+\Delta t].
$$

The effective interval $B=[l,h]$ is obtained by clamping both endpoints
of $S$ to $A$:

$$
B=[\mathrm{clamp}_A(p-v_-\Delta t),\
   \mathrm{clamp}_A(p+v_+\Delta t)].
$$

Without slew, $B=A$. If $S$ and $A$ overlap, $B$ is their intersection;
otherwise it is the nearest endpoint of $A$. Amplitude takes priority over
slew, for example immediately after narrowing output bounds at runtime.
The returned command becomes the next slew origin, even when amplitude
priority caused it to fall outside $S$.

For `AntiWindup::partial_integration`, let

$$
u_{\mathrm{before}}=P_k+D_k+I_{k-1}+F_k
$$

where $F_k$ is the feedforward output (zero for standalone PID or a
Controller without feedforward). The admitted increment is

$$
\Delta I'_k=
\begin{cases}
\min(\Delta I_k,\max(0,h-u_{\mathrm{before}})), & \Delta I_k>0,\ h\text{ finite},\\
\max(\Delta I_k,\min(0,l-u_{\mathrm{before}})), & \Delta I_k<0,\ l\text{ finite},\\
\Delta I_k,&\text{otherwise}.
\end{cases}
$$

This allows integration that relieves saturation and limits new integration
in the direction of saturation. It does not back-calculate or reset an
already accumulated integral. When $K_i=0$, no integral increment is
computed. The final command uses the same effective bounds:

$$
I_k=I_{k-1}+\Delta I'_k,\qquad
u_k=\mathrm{clamp}_{B}(P_k+D_k+I_k+F_k).
$$

For `AntiWindup::none`, use $\Delta I'_k=\Delta I_k$.

These are mathematical descriptions, not a required floating-point
evaluation order. The implementation avoids subtracting an output bound
when the command already exceeds it and integrates the total command with
feedforward directly instead of shifting the output interval.

External limiting or actuator dynamics are outside the anti-windup
contract. Use the returned command as the intended actuator input.

## Control terms

`Pid` and `Controller` also provide `update_with_terms(...)` with the
same arguments, preconditions and state transition as `update(...)`.
Use one or the other for a sample, not both. The result is a value of
`ControlTerms<T>`, a copy of the contributions from that completed step:

| Member | Meaning |
| --- | --- |
| `proportional`, `integral`, `derivative` | Actual gain-applied terms; integral after anti-windup. |
| `feedforward` | Optional raw FF contribution, disengaged for standalone PID or disabled FF; an enabled FF returning zero is engaged. |
| `unclamped_output` | Total after integration, immediately before final clipping. |
| `output` | Final command, adopted as the next slew origin if enabled. |
| `effective_bounds` | The interval used for anti-windup and clipping, including amplitude priority over slew. |

The total uses the implemented arithmetic order, `(P + D) + I`, adding
FF only when enabled; reconstructing it from the displayed fields can
differ slightly due to floating-point rounding or contraction. The raw
terms are not independently clipped. Both update forms share one kernel
and select the return type at compile time; the ordinary scalar path
does not construct diagnostics, and no additional state is stored.

## Standalone processing components

The first-order low-pass filter uses backward Euler:

$$
\alpha=\frac{\Delta t}{\tau+\Delta t},\qquad
z_k=(1-\alpha)z_{k-1}+\alpha x_k.
$$

Zero $\tau$ passes the input through and updates the output history.
The implementation computes the smaller interpolation coefficient directly
to avoid unnecessary overflow or loss of the smaller term.

The standalone differentiator uses the same backward-Euler difference
kernel as PID:

$$
q_k=\frac{\tau q_{k-1}+x_k-x_{k-1}}{\tau+\Delta t}.
$$

A zero time constant gives the unfiltered difference quotient. The
input difference must itself be representable. Both filters preserve
their histories during valid retuning.

`RateLimiter<T>` applies $\mathrm{clamp}_{S}(x_k)$ and adopts the result
as the next origin. A zero rate prevents movement in the corresponding
numeric direction. It does not imply zero acceleration or braking.
`reachable(dt)` reads the interval without committing a command.

See [basic components](components.md) for precise configuration and reset
behavior.

## Trapezoidal reference profiler

The profiler computes an analytic position, velocity and acceleration
reference from the current state to a goal with zero terminal velocity.
Velocity and acceleration limits are symmetric and strictly positive.
A long move has constant-acceleration, constant-velocity and
constant-deceleration phases; a shorter move is triangular.

During an individual constant-acceleration phase starting at $(x_0,v_0)$,
the reference is sampled analytically:

$$
x(t)=x_0+v_0 t+\tfrac12 a t^2,\qquad v(t)=v_0+a t .
$$

The phase plan is retained while the goal remains unchanged. A goal change
replans from the current reference without clamping its velocity. A step
can cross multiple phases, and at the terminal time or later the reference
is exactly the goal with zero velocity and acceleration. The acceleration
is the instantaneous right-continuous reference, not the average over the
last sample period.

A goal inside the stopping distance can require passing it and reversing.
This is a reference generator, not a jerk-limited planner or guarantee of
plant motion. See [TrapezoidalProfiler](trapezoidal_profiler.md) for retuning,
initial velocity and representability conditions.

## Controller update and lifecycle

Controller owns its optional profiler and feedforward callable by value.
Each update performs the following in order:

1. Use the held target directly, or advance the profiler once to generate a
   reference.
2. Determine the effective output interval, and if configured evaluate the
   feedforward callable once using the full generated reference (or the held
   scalar target when unprofiled) and sampling period (seconds). PID uses
   the reference position.
3. Calculate the PID command with the effective output bounds and
   feedforward. Adopt the returned command as the next slew origin if
   enabled.

`set_target` changes only the goal. It does not reset the histories.
`reset` clears the PID integral and derivative, seeds previous samples and
the slew origin when present, and with profiling seeds the reference from
the measurement and specified initial velocity (zero by default). The
optional feedforward reset hook receives the initial reference if it accepts
one; otherwise the no-argument hook is called when available.

`configure` changes numeric PID and output settings, not the optional
component types or feedforward/profiler state. A successful PID
configuration may clear the integral when the integral gain is zero.
Profiler limits are configured separately through the owned profiler.

Measurement filtering and reference slew may be composed from standalone
components. No implicit measurement filter, reference slew, output filter,
or safety layer is added to the Controller. See the
[Controller guide](controller.md) for API and hook constraints.
