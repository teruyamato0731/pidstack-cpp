# Development

[Documentation](README.md)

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

## Consumer and package checks

```sh
mise run check:package
```

See [installation](installation.md) for the supported integration methods and
[examples](../examples/README.md) for standalone examples.

The [numerical contract](numerical-contract.md) records the implemented
algorithm and lifecycle behavior.

## Embedded verification

See [Cortex-M cost and link probe](../benchmarks/README.md) for the
`mise run bench:size` task and its scope.
