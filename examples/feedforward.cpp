#include <chrono>
#include <pidstack/controller.hpp>

struct VelocityFeedforward {
  double gain = 0.5;

  auto operator()(double target, double /*dt*/) const noexcept -> double {
    return gain * target;
  }
};

auto main() -> int {
  using namespace std::chrono_literals;
  using namespace pidstack;

  auto controller = controller_builder<double>()
                        .with_pid({.kp = 1.0, .ki = 0.5})
                        .with_output_bounds({-0.75, 0.75})
                        .with_output_rate({.rise_rate = 2.0, .fall_rate = 1.0})
                        .with_anti_windup<AntiWindup::partial_integration>()
                        .with_feedforward(VelocityFeedforward{})
                        .build();
  controller.reset(0.0, 0.0, 0.0);
  controller.set_target(1.0);

  constexpr auto dt = 250ms;
  // Slew and amplitude limits constrain the total PID + feedforward.
  const auto terms = controller.update_with_terms(0.0, dt);
  if (terms.proportional != 1.0 || terms.integral != 0.0 ||
      terms.derivative != 0.0 || terms.feedforward != 0.5 ||
      terms.unclamped_output != 1.5 || terms.output != 0.5 ||
      terms.effective_bounds.lower != -0.25 ||
      terms.effective_bounds.upper != 0.5)
    return 1;
  if (controller.update(0.0, dt) != 0.75) return 1;
  controller.feedforward().gain = 0.25;
  controller.set_target(0.0);
  if (controller.update(0.25, dt) != 0.5) return 1;

  // With zero feedback error, the new FF value is 0.125. The fall-rate
  // constraint takes one intermediate step before reaching that command.
  controller.set_target(0.5);
  if (controller.update(0.5, dt) != 0.25) return 1;
  if (controller.update(0.5, dt) != 0.125) return 1;
}
