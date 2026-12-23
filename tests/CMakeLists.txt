find_package(GTest 1.17.0 QUIET)
if(NOT GTest_FOUND)
  include(FetchContent)
  set(BUILD_GMOCK OFF)
  set(INSTALL_GTEST OFF)
  if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
  endif()
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/releases/download/v1.17.0/googletest-1.17.0.tar.gz
    URL_HASH SHA256=65fab701d9829d38cb77c14acdc431d2108bfdbf8979e40eb8ae567edf10b27c)
  FetchContent_MakeAvailable(googletest)
endif()

# Smoke test remains independent of GoogleTest and compiled without RTTI/exceptions.
add_executable(pidstack_smoke smoke.cpp)
target_link_libraries(pidstack_smoke PRIVATE pidstack::pidstack)
target_compile_options(pidstack_smoke PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Werror;-fno-exceptions;-fno-rtti>)
add_test(NAME pidstack_smoke COMMAND pidstack_smoke)

add_executable(pidstack_controller_composition ../examples/controller_composition.cpp)
target_link_libraries(pidstack_controller_composition PRIVATE pidstack::pidstack)
target_compile_options(pidstack_controller_composition PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Werror;-fno-exceptions;-fno-rtti>)
add_test(NAME pidstack_controller_composition COMMAND pidstack_controller_composition)

add_executable(pidstack_cascade ../examples/cascade.cpp)
target_link_libraries(pidstack_cascade PRIVATE pidstack::pidstack)
target_compile_options(pidstack_cascade PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Werror;-fno-exceptions;-fno-rtti>)
add_test(NAME pidstack_cascade COMMAND pidstack_cascade)

add_executable(pidstack_tests test_foundation.cpp test_components.cpp test_pid.cpp test_controller.cpp)
target_link_libraries(pidstack_tests PRIVATE pidstack::pidstack GTest::gtest_main)
target_compile_options(pidstack_tests PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Werror>)
include(GoogleTest)
gtest_discover_tests(pidstack_tests)
