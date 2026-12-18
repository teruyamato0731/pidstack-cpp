add_executable(pidstack_smoke smoke.cpp)
target_link_libraries(pidstack_smoke PRIVATE pidstack::pidstack)
target_compile_options(pidstack_smoke PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Werror;-fno-exceptions;-fno-rtti>)
add_test(NAME pidstack_smoke COMMAND pidstack_smoke)
