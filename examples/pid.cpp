#include <chrono>
#include <pidstack/pid.hpp>

auto main() -> int {
  using namespace std::chrono_literals;
  using pidstack::AntiWindup;

  // Derivative on measurement, with partial integration at the actuator limit.
  pidstack::Pid<double, AntiWindup::partial_integration> pid(
      {.kp = 2.0, .ki = 1.0, .kd = 0.5, .gamma = 0.0, .tau_d = 0.25});
  pid.reset(0.0, 0.0);

  constexpr auto dt = 250ms;
  constexpr pidstack::Range<double> bounds{-1.0, 1.0};
  // The first sample saturates; its positive integral increment is rejected.
  if (pid.update(1.0, 0.0, dt, bounds) != 1.0) return 1;
  // P = 1, D = -0.5, I = 0.125 after the measurement changes.
  if (pid.update(1.0, 0.5, dt, bounds) != 0.625) return 1;
}
