# Installation

[Project README](../README.md) | [Controller](controller.md) | [Examples](../examples/)

All CMake integration methods provide the header-only interface target
`pidstack::pidstack`, propagate C++20, and do not require GoogleTest or
application-specific compiler flags.

## Requirements

- C++20 compiler and standard library.
- CMake 3.21 or newer for CMake integration.
- GCC 15 and Clang 22 are tested on Linux; these are not minimum compiler
  versions. The library requires no RTTI, exceptions or dynamic allocation.
  User-defined components must satisfy their own documented contracts.

Embedded hardware and target toolchains have not yet been independently
verified. Select CPU/FPU flags and runtime libraries for your application.

## FetchContent

Use a pinned source revision. There is no published release tag yet; the
following is a source revision supporting the interface target.

```cmake
include(FetchContent)
FetchContent_Declare(
    pidstack
    GIT_REPOSITORY https://github.com/teruyamato0731/pidstack-cpp.git
    GIT_TAG f4229bc1a266b02a712bd9a9c3e326737116af38
)
FetchContent_MakeAvailable(pidstack)
target_link_libraries(your_target PRIVATE pidstack::pidstack)
```

## add_subdirectory

For a local source checkout or vendored copy:

```cmake
add_subdirectory(path/to/pidstack-cpp)
target_link_libraries(your_target PRIVATE pidstack::pidstack)
```

Tests and examples are not added to the parent project.

## find_package and installation

From the pidstack source directory:

```sh
cmake -S . -B build/install -DBUILD_TESTING=OFF -DPIDSTACK_INSTALL=ON
cmake --install build/install --prefix "$HOME/.local"
```

No compilation is required. The installation contains public headers,
CMake package files and the license. In the consuming CMake project:

```cmake
find_package(pidstack 0.1 CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE pidstack::pidstack)
```

Configure the consuming project with `-DCMAKE_PREFIX_PATH="$HOME/.local"`
if the installation prefix is not already found by CMake.

The CMake package version is 0.1.0, not yet a published release.
The package uses same-minor version compatibility.

## CMake options

| Option | Default | Purpose |
| --- | --- | --- |
| `BUILD_TESTING` | ON standalone | Build unit tests and examples (GoogleTest required) |
| `PIDSTACK_BUILD_EXAMPLES` | OFF standalone | Build examples even without tests |
| `PIDSTACK_INSTALL` | ON standalone; OFF as dependency | Install headers, CMake package and license |

The project only adds its own tests and examples when it is the top-level
CMake project. To verify source integration and relocatable installation,
run `mise run check:package` from a checkout.

## Direct headers

Add `include/` to your compiler search path (e.g.
`-I/path/to/pidstack-cpp/include`) and include `<pidstack/pidstack.hpp>`.
Select C++20 or newer. No separate compiled pidstack library or generated
files are needed.
