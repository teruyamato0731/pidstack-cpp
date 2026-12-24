#include <array>
#include <chrono>
#include <cstddef>
#include <pidstack/pidstack.hpp>

auto main() -> int {
  using namespace std::chrono_literals;

  pidstack::RateLimiter<double> reference(
      pidstack::RateLimiterConfig<double>::symmetric(2.0));
  pidstack::LowPassFilter<double> measurement({0.25});
  pidstack::Controller controller{pidstack::ControllerConfig<double>{
      .pid = {.kp = 1.0}, .output_bounds = {-0.625, 0.625}}};

  reference.reset(0.0);
  measurement.reset(0.0);
  controller.reset(0.0, 0.0);

  constexpr auto dt = 250ms;
  constexpr double target = 1.0;
  constexpr std::array raw_samples{0.0, 0.5, 1.0};
  // References: 0.5, 1.0, 1.0. Filtered measurements: 0.0, 0.25, 0.625.
  // The middle command (0.75 before clipping) hits the amplitude limit.
  constexpr std::array expected{0.5, 0.625, 0.375};

  for (std::size_t i = 0; i < raw_samples.size(); ++i) {
    controller.set_target(reference.update(target, dt));
    const auto measured = measurement.update(raw_samples[i], dt);
    if (controller.update(measured, dt) != expected[i]) return 1;
  }
}
