#include <concepts>
#include <pidstack/pidstack.hpp>
#include <type_traits>

namespace pidstack {
template <std::floating_point T>
struct smoke_type {
  using value_type = T;
};
}  // namespace pidstack

static_assert(std::is_same_v<pidstack::smoke_type<float>::value_type, float>);
static_assert(std::is_same_v<pidstack::smoke_type<double>::value_type, double>);

auto main() -> int {
  constexpr bool cxx20 = (__cplusplus >= 202002L);
  if (!cxx20) return 1;
  pidstack::Range<double> amplitude{-1.0, 1.0};
  pidstack::LowPassFilter<double> filter({1.0});
  pidstack::Differentiator<double> derivative({1.0});
  pidstack::RateLimiter<double> limiter({1.0, 1.0});
  if (!amplitude.validate() || !filter.configure({1.0}) ||
      !derivative.configure({1.0}) || !limiter.configure({1.0})) {
    return 1;
  }
  const auto filtered = filter.update(1.0, 1.0);
  const auto differentiated = derivative.update(filtered, 1.0);
  const auto limited = limiter.update(differentiated, 1.0);
  pidstack::Pid<double, pidstack::AntiWindup::partial_integration> pid(
      {.ki = 1.0});
  const auto terms = pid.update_with_terms(2.0, 0.0, 1.0, amplitude);
  pidstack::TrapezoidalProfiler<double> profiler({1.0, 1.0});
  const auto reference = profiler.update(2.0, 3.0);
  return limited == 0.25 && terms.output == 1.0 && terms.integral == 1.0 &&
                 !terms.feedforward && reference.position == 2.0 &&
                 reference.velocity == 0.0 && reference.acceleration == 0.0
             ? 0
             : 1;
}
