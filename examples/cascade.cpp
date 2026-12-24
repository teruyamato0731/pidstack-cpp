#include <array>
#include <chrono>
#include <cstddef>
#include <pidstack/pidstack.hpp>

auto main() -> int {
  using namespace std::chrono_literals;
  using pidstack::AntiWindup;

  // Outer position loop produces a bounded velocity target.
  pidstack::Controller position{pidstack::ControllerConfig<double>{
      .pid = {.kp = 2.0}, .output_bounds = {-1.0, 1.0}}};
  pidstack::Pid<double, AntiWindup::partial_integration> velocity(
      {.kp = 0.5, .ki = 1.0});
  position.reset(1.0, 0.0);
  velocity.reset(0.0, 0.0);

  constexpr pidstack::Range<double> actuator_bounds{-0.75, 0.75};
  constexpr auto dt = 250ms;
  constexpr std::array positions{0.0, 0.25, 0.75, 1.0};
  constexpr std::array velocities{0.0, 0.5, 0.5, 0.25};
  constexpr std::array expected{0.75, 0.75, 0.25, -0.1875};

  for (std::size_t i = 0; i < positions.size(); ++i) {
    const double target_velocity = position.update(positions[i], dt);
    const double feedforward = 0.5 * target_velocity;
    // The inner PID must see the remaining actuator range after feedforward,
    // rather than integrate against the unshifted limit.
    const pidstack::Range<double> feedback_bounds{
        actuator_bounds.lower - feedforward,
        actuator_bounds.upper - feedforward};
    const double feedback =
        velocity.update(target_velocity, velocities[i], dt, feedback_bounds);
    const double output = actuator_bounds.clamp(feedforward + feedback);
    if (output != expected[i]) return 1;
  }
}
