cmake_minimum_required(VERSION 3.21)
project(pidstack VERSION 0.2.0 LANGUAGES CXX)

include(GNUInstallDirs)

add_library(pidstack INTERFACE)
add_library(pidstack::pidstack ALIAS pidstack)
target_include_directories(
  pidstack INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_compile_features(pidstack INTERFACE cxx_std_20)

option(PIDSTACK_INSTALL "Install pidstack headers and CMake package files" ${PROJECT_IS_TOP_LEVEL})

if(PIDSTACK_INSTALL)
  include(CMakePackageConfigHelpers)
  set(PIDSTACK_INSTALL_CMAKEDIR "${CMAKE_INSTALL_DATADIR}/cmake/pidstack")

  install(TARGETS pidstack EXPORT pidstackTargets)
  install(DIRECTORY include/pidstack DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
  install(FILES LICENSE DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/pidstack")
  install(EXPORT pidstackTargets NAMESPACE pidstack:: DESTINATION "${PIDSTACK_INSTALL_CMAKEDIR}")
  configure_package_config_file(
    cmake/pidstackConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/pidstackConfig.cmake"
    INSTALL_DESTINATION "${PIDSTACK_INSTALL_CMAKEDIR}"
  )
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/pidstackConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY SameMinorVersion
    ARCH_INDEPENDENT
  )
  install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/pidstackConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/pidstackConfigVersion.cmake"
    DESTINATION "${PIDSTACK_INSTALL_CMAKEDIR}")
endif()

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
