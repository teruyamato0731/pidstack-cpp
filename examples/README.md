# Examples

[Documentation](../docs/README.md)

Each example is a complete C++20 program using illustrative inputs and
checking the expected output. No hardware, ROS 2 or GoogleTest is needed.

| Example | Demonstrates |
| --- | --- |
| [pid.cpp](pid.cpp) | Standalone PID, derivative on measurement, filtered derivative and partial integration. |
| [filters.cpp](filters.cpp) | Low-pass filtering and filtered differentiation. |
| [rate_limiter.cpp](rate_limiter.cpp) | Amplitude bounds and asymmetric rise/fall slew limits. |
| [trapezoidal_profile.cpp](trapezoidal_profile.cpp) | Standalone analytic acceleration, cruise and deceleration reference. |
| [feedforward.cpp](feedforward.cpp) | User-defined feedforward, output amplitude/slew and partial integration. |
| [controller_composition.cpp](controller_composition.cpp) | Reference slew, measurement low-pass filtering and bounded feedback. |
| [cascade.cpp](cascade.cpp) | Outer position control and inner velocity PI, with feedforward and saturation-aware integration. |
| [profiled_feedforward.cpp](profiled_feedforward.cpp) | Owned trapezoidal profiler and velocity/acceleration feedforward with output bounds. |

## Build and run

From the repository root:

```sh
cmake -S . -B build/examples -DBUILD_TESTING=OFF -DPIDSTACK_BUILD_EXAMPLES=ON
cmake --build build/examples --parallel
for example in build/examples/examples/pidstack_*; do
  "$example"
done
```

Or compile an individual source directly:

```sh
c++ -std=c++20 -Iinclude examples/profiled_feedforward.cpp -o profiled_feedforward
./profiled_feedforward
```

The programs exit with status zero if their checks pass. When
`BUILD_TESTING=ON`, these programs are also registered with CTest.
See [Usage](../docs/usage.md) for smaller code snippets.
