# pidstack-cpp

A C++20 header-only control library for embedded and robotics applications (under development).

**Status:** Basic range, filtering, differentiation and rate limiting components are available. PID and integrated controllers are not implemented yet.

## Development

Requires CMake 3.21+, a C++20 compiler and optionally [mise](https://mise.jdx.dev/).

```sh
mise run test
```

Or without mise:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

CMake exposes the `pidstack::pidstack` INTERFACE target (C++20, include path propagation). The current public header is `#include <pidstack/pidstack.hpp>`; see the [component guide](docs/components.md) for available APIs.

The [initial specification](docs/specification.md) describes the intended behavior and scope of the initial release; specific C++ APIs remain provisional.

## License

MIT, see [LICENSE](LICENSE).
