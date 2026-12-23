cmake_minimum_required(VERSION 3.21)
project(pidstack LANGUAGES CXX)

add_library(pidstack INTERFACE)
add_library(pidstack::pidstack ALIAS pidstack)
target_include_directories(pidstack INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(pidstack INTERFACE cxx_std_20)

if(PROJECT_IS_TOP_LEVEL)
  include(CTest)
  option(PIDSTACK_BUILD_EXAMPLES "Build runnable examples without requiring tests" OFF)
  if(BUILD_TESTING OR PIDSTACK_BUILD_EXAMPLES)
    add_subdirectory(examples)
  endif()
  if(BUILD_TESTING)
    add_subdirectory(tests)
  endif()
endif()
