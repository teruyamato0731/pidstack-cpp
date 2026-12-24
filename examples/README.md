# Examples

[Documentation](../docs/README.md)

Each example is a complete C++20 program using illustrative inputs and
checking the expected output. No hardware, ROS 2 or GoogleTest is needed.

| Example | Demonstrates |
| --- | --- |
| [controller_composition.cpp](controller_composition.cpp) | Reference slew, measurement low-pass filtering and bounded feedback. |
| [cascade.cpp](cascade.cpp) | Outer position control and inner velocity PI, with feedforward and saturation-aware integration. |
| [profiled_feedforward.cpp](profiled_feedforward.cpp) | Owned trapezoidal profiler and velocity/acceleration feedforward with output bounds. |

## Build and run

From the repository root:

```sh
cmake -S . -B build/examples -DBUILD_TESTING=OFF -DPIDSTACK_BUILD_EXAMPLES=ON
cmake --build build/examples --parallel
./build/examples/examples/pidstack_controller_composition
./build/examples/examples/pidstack_cascade
./build/examples/examples/pidstack_profiled_feedforward
```

Or compile an individual source directly:

```sh
c++ -std=c++20 -Iinclude examples/profiled_feedforward.cpp -o profiled_feedforward
./profiled_feedforward
```

The programs exit with status zero if their checks pass. When
`BUILD_TESTING=ON`, these programs are also registered with CTest.
See [Usage](../docs/usage.md) for smaller code snippets.
