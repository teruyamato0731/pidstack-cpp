#include <cmath>
#include <pidstack/pidstack.hpp>

auto main() -> int {
  static_assert(__cplusplus >= 202002L);

  pidstack::Controller controller{
      pidstack::ControllerConfig<double>{.pid = {.kp = 2.0}}};
  controller.set_target(0.5);
  if (controller.update(0.25, 0.01) != 0.5) return 1;

  auto profiled =
      pidstack::controller_builder<double>()
          .with_pid({.kp = 2.0})
          .with_anti_windup<pidstack::AntiWindup::partial_integration>()
          .with_profiler(pidstack::TrapezoidalProfiler{
              pidstack::TrapezoidalProfilerConfig<double>{1.0, 2.0}})
          .with_feedforward(
              [](const pidstack::ProfileReference<double>& ref,
                 double /*dt*/) noexcept { return 0.5 * ref.velocity; })
          .build();
  profiled.reset(0.0, 0.0);
  profiled.set_target(1.0);
  const auto output = profiled.update(0.0, 0.1);
  return std::abs(output - 0.12) < 1e-12 ? 0 : 2;
}
