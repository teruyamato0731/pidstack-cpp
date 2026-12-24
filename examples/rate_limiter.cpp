#include <chrono>
#include <pidstack/range.hpp>
#include <pidstack/rate_limiter.hpp>

auto main() -> int {
  using namespace std::chrono_literals;

  // Clamp a requested command, then limit its change independently.
  constexpr pidstack::Range<double> bounds{-1.0, 1.0};
  pidstack::RateLimiter<double> limiter({.rise_rate = 2.0, .fall_rate = 1.0});
  limiter.reset(0.0);

  constexpr auto dt = 250ms;
  if (limiter.update(bounds.clamp(2.0), dt) != 0.5) return 1;
  if (limiter.update(bounds.clamp(2.0), dt) != 1.0) return 1;
  if (limiter.update(bounds.clamp(-2.0), dt) != 0.75) return 1;
}
