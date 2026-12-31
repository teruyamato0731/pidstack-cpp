<h1 align="center">pidstack-cpp</h1>

<p align="center">
  A C++20 header-only control library for embedded systems and robotics.
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-cpp/actions/workflows/ci.yml?query=branch%3Amain"><img src="https://github.com/teruyamato0731/pidstack-cpp/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI"></a>
  <a href="https://github.com/teruyamato0731/pidstack-cpp/releases/latest"><img src="https://img.shields.io/github/v/release/teruyamato0731/pidstack-cpp" alt="Release"></a>
  <a href="LICENSE"><img src="https://img.shields.io/github/license/teruyamato0731/pidstack-cpp" alt="License"></a>
  <a href="docs/installation.md#requirements"><img src="https://img.shields.io/badge/C%2B%2B-20-blue?logo=cplusplus&amp;logoColor=white" alt="C++20"></a>
</p>

<p align="center">
  <a href="docs/README.md">Documentation</a> |
  <a href="examples/">Examples</a> |
  <a href="https://github.com/teruyamato0731/pidstack-cpp/releases">Releases</a>
</p>

## Features

- Header-only C++20, without library-managed allocation, exceptions, RTTI or external library dependencies.
- Standalone two-degree-of-freedom PID with setpoint weighting and optional anti-windup.
- Range, low-pass filter, differentiator and asymmetric rate limiter.
- Analytic trapezoidal and triangular reference profiles.
- Composable Controller with optional output slew, typed feedforward and reference profiling.
- Optional actual P/I/D/FF contributions, pre-clipping output and effective bounds for tuning.

## Requirements

A C++20 compiler and standard library (GCC 15 and Clang 22 tested on Linux).
CMake 3.21+ is required for CMake integration. See [Installation](docs/installation.md)
for toolchain and embedded requirements.

## CMake

```cmake
include(FetchContent)
FetchContent_Declare(
    pidstack
    GIT_REPOSITORY https://github.com/teruyamato0731/pidstack-cpp.git
    GIT_TAG v0.2.0
)
FetchContent_MakeAvailable(pidstack)
target_link_libraries(your_target PRIVATE pidstack::pidstack)
```

See [Installation](docs/installation.md) for release archives, local
sources, installed packages and direct header inclusion. Consult the selected
release's documentation when using a pinned tag. GoogleTest is only needed for the repository tests.

## Quick Start

```cpp
#include <pidstack/pidstack.hpp>

auto main() -> int {
  pidstack::Controller controller{
      pidstack::ControllerConfig<double>{.pid = {.kp = 2.0}}};
  controller.set_target(0.5);
  const auto output = controller.update(0.25, 0.01);  // 10 ms
  return output == 0.5 ? 0 : 1;
}
```

The controller holds the target; the caller supplies the measurement and
sampling period. See [Usage](docs/usage.md) for initialization, retuning and
optional components.

## Documentation

- [Installation](docs/installation.md): integrate pidstack in your project.
- [Usage](docs/usage.md): choose a PID or Controller and compose components.
- [API reference](docs/api.md): type and member reference.
- [Numerical contract](docs/numerical-contract.md): control algorithms and behavior.
- [Examples](examples/README.md): complete runnable programs.
- [All documentation](docs/README.md): developer and release guides.

## License

This project is licensed under the [MIT License](LICENSE).
