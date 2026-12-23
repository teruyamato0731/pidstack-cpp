add_executable(pidstack_controller_composition controller_composition.cpp)
add_executable(pidstack_cascade cascade.cpp)

foreach(target IN ITEMS pidstack_controller_composition pidstack_cascade)
  target_link_libraries(${target} PRIVATE pidstack::pidstack)
  target_compile_options(${target} PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Werror;-fno-exceptions;-fno-rtti>)
  if(BUILD_TESTING)
    add_test(NAME ${target} COMMAND ${target})
  endif()
endforeach()
