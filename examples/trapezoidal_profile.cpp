#include <chrono>
#include <pidstack/trapezoidal_profiler.hpp>

auto main() -> int {
  using namespace std::chrono_literals;
  using namespace pidstack;

  TrapezoidalProfiler profiler{
      TrapezoidalProfilerConfig{.max_velocity = 1.0, .max_acceleration = 2.0}};
  profiler.reset(0.0);

  constexpr auto dt = 500ms;
  constexpr double goal = 1.0;
  // 0.5 s acceleration, 0.5 s cruise, 0.5 s deceleration.
  const auto first = profiler.update(goal, dt);
  if (first.position != 0.25 || first.velocity != 1.0) return 1;
  const auto second = profiler.update(goal, dt);
  if (second.position != 0.75 || second.velocity != 1.0) return 1;
  const auto final = profiler.update(goal, dt);
  if (final.position != goal || final.velocity != 0.0 ||
      final.acceleration != 0.0)
    return 1;
}
