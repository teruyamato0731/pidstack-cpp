#include <pidstack/pidstack.hpp>

auto main() -> int {
  static_assert(__cplusplus >= 202002L);

  pidstack::Controller controller{
      pidstack::ControllerConfig<double>{.pid = {.kp = 2.0}}};
  controller.set_target(0.5);
  return controller.update(0.25, 0.01) == 0.5 ? 0 : 1;
}
