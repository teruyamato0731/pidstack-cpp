#include <chrono>
#include <pidstack/differentiator.hpp>
#include <pidstack/low_pass_filter.hpp>

auto main() -> int {
  using namespace std::chrono_literals;

  pidstack::LowPassFilter<double> position({0.25});
  pidstack::Differentiator<double> velocity({0.25});
  position.reset(0.0);
  velocity.reset(0.0);

  constexpr auto dt = 250ms;
  const auto x1 = position.update(2.0, dt);
  const auto v1 = velocity.update(x1, dt);
  if (x1 != 1.0 || v1 != 2.0) return 1;

  const auto x2 = position.update(2.0, dt);
  const auto v2 = velocity.update(x2, dt);
  if (x2 != 1.5 || v2 != 2.0) return 1;
}
