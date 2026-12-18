# Basic components

All components support floating-point types. Include <pidstack/pidstack.hpp> or the individual header. No allocation, exceptions or RTTI are required.

Constructors require valid configuration. Use the static validate(config) before construction if necessary. configure(config) rejects invalid values without changing configuration or state. config() returns a copy. Updates require finite inputs, positive finite dt in seconds and representable intermediate values and results. Duration overloads convert to floating-point seconds, with the same preconditions after conversion. State starts at zero; reset explicitly establishes finite initial state. Retuning preserves state.

- Range<T>: closed interval, including point intervals. Infinite endpoints are permitted only when the interval contains finite values. NaN and reversed bounds are invalid. clamp requires a valid interval and finite input. constrain(other) clamps both endpoints of another valid interval; disjoint intervals become the nearest endpoint, rather than an empty intersection.
- LowPassFilter<T>: finite nonnegative tau, backward Euler, tau=0 passes through. Scaled coefficient and lerp avoid unnecessary overflow.
- Differentiator<T>: finite nonnegative tau, backward Euler filtered difference, tau=0 gives raw difference. reset(previous, derivative) sets both histories. A nonzero first sample after default construction produces a difference from zero. Scaled denominator avoids computing delta/dt before filtering; the input difference itself must be representable.
- RateLimiter<T>: finite nonnegative rise and fall rates; zero prohibits motion in that direction. reachable(dt) is nonmutating; update clamps and adopts the result. reset sets the last adopted value. Rates refer to numeric direction, not acceleration.

```cpp
#include <pidstack/pidstack.hpp>
pidstack::LowPassFilter<double> filter({0.1});
pidstack::Differentiator<double> derivative({0.05});
pidstack::RateLimiter<double> limiter({2.0, 1.0});
auto y = filter.update(1.0, 0.01);
auto d = derivative.update(y, 0.01);
auto u = limiter.update(d, 0.01);
```

PID and integrated controllers are not implemented yet.
