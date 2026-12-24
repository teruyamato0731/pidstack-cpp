# Documentation

## Using pidstack

- [Installation](installation.md): CMake and direct header integration.
- [Usage](usage.md): choose a control component, initialize and update it.
- [API reference](api.md): types, operations, configuration and preconditions.
- [Numerical contract](numerical-contract.md): algorithms, constraints and lifecycle.
- [Examples](../examples/README.md): complete runnable programs.

## Component reference

- [Basic components](components.md): Range, LowPassFilter, Differentiator and RateLimiter.
- [Standalone PID](pid.md): setpoint weighting, retuning and anti-windup.
- [Controller](controller.md): output constraints, feedforward and reference profiling.
- [TrapezoidalProfiler](trapezoidal_profiler.md): analytic position, velocity and acceleration references.

## Developing pidstack

- [Development](development.md): build, tests, formatting and package checks.
- [Release guide](release.md): prepare, publish and verify tagged archives.
- [Cortex-M probes](../benchmarks/README.md): embedded compilation, linking and size measurement.

Return to the [project README](../README.md).
