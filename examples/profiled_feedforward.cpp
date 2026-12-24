#include <array>
#include <chrono>
#include <cstddef>
#include <pidstack/pidstack.hpp>

struct MotionFeedforward {
  double kv;
  double ka;
  double velocity{};
  double acceleration{};

  void set_reference(pidstack::ProfileReference<double> ref) noexcept {
    velocity = ref.velocity;
    acceleration = ref.acceleration;
  }

  auto operator()(double /*target*/, double /*dt*/) const noexcept -> double {
    return kv * velocity + ka * acceleration;
  }
};

auto main() -> int {
  using namespace std::chrono_literals;
  using namespace pidstack;

  Controller controller{
      ControllerConfig<double>{.pid = {.kp = 2.0},
                               .output_bounds = {-0.875, 0.875}},
      MotionFeedforward{.kv = 0.5, .ka = 0.125},
      TrapezoidalProfiler{TrapezoidalProfilerConfig{.max_velocity = 1.0,
                                                    .max_acceleration = 2.0}}};

  controller.reset(0.0, 0.0);

  constexpr auto dt = 250ms;
  constexpr double goal = 1.5;
  controller.set_target(goal);
  // Illustrative measurements: the plant follows the previous reference.
  constexpr std::array measured{0.0,  0.0625, 0.25, 0.5,
                                0.75, 1.0,    1.25, 1.4375};
  constexpr std::array expected{0.625, 0.875, 0.875, 0.875,
                                0.875, 0.75,  0.375, 0.125};

  for (std::size_t i = 0; i < measured.size(); ++i) {
    if (controller.update(measured[i], dt) != expected[i]) return 1;
  }
  const auto terminal = controller.profiler().reference();
  if (terminal.position != goal || terminal.velocity != 0.0 ||
      terminal.acceleration != 0.0)
    return 1;
}
