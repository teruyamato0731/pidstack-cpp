# pidstack-cpp

A C++20 header-only control library for embedded and robotics applications (under development).

**Status:** Standalone PID, range, filtering, differentiation, rate limiting, and an analytic [trapezoidal reference profiler](docs/trapezoidal_profiler.md) are available. The initial [Controller](docs/controller.md) combines PID with output constraints, typed user-defined feedforward, and optional reference profiling.

## Development

Requires CMake 3.21+, a C++20 compiler and optionally [mise](https://mise.jdx.dev/). Tests use GoogleTest 1.17.0 or newer; CMake fetches the pinned 1.17.0 release if a suitable system installation is unavailable. GoogleTest is not a library dependency.

```sh
mise run test
mise run format
mise run format:check
```

Formatting requires clang-format 22. CI checks formatting and can post suggested fixes on same-repository pull requests. Use trailing return types for explicit non-void function return types; keep `void` and deduced `auto` as-is.

Or build and test without mise:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

CMake exposes the `pidstack::pidstack` INTERFACE target (C++20, include path propagation). The public header is `#include <pidstack/pidstack.hpp>`; see the [component guide](docs/components.md) for basic components or the [standalone PID guide](docs/pid.md) for setpoint weighting, retuning, and anti-windup.

The [initial specification](docs/specification.md) describes the intended behavior and scope of the initial release; specific C++ APIs remain provisional.

## Examples

The [runnable examples](examples/) demonstrate input-stage composition and
position/velocity cascade control with external feedforward, and an analytic
profile with velocity/acceleration feedforward. Build them
without downloading GoogleTest:

```sh
cmake -S . -B build/examples -DBUILD_TESTING=OFF -DPIDSTACK_BUILD_EXAMPLES=ON
cmake --build build/examples --parallel
```

When `BUILD_TESTING=ON`, examples are also built and registered with CTest.

## License

MIT, see [LICENSE](LICENSE).
