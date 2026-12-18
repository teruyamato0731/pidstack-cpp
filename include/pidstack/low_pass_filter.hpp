#pragma once
#include <chrono>
#include <cmath>
#include <concepts>
namespace pidstack {
template<std::floating_point T> struct LowPassFilterConfig { T tau{}; };
template<std::floating_point T> class LowPassFilter {
public:
    using config_type = LowPassFilterConfig<T>;
    explicit constexpr LowPassFilter(config_type c = {}) noexcept : config_(c) {}
    [[nodiscard]] static bool validate(config_type c) noexcept { return std::isfinite(c.tau) && c.tau >= T{}; }
    [[nodiscard]] constexpr config_type config() const noexcept { return config_; }
    bool configure(config_type c) noexcept { if (!validate(c)) return false; config_=c; return true; }
    constexpr void reset(T value = {}) noexcept { value_=value; }
    T update(T x, T dt) noexcept {
        if (config_.tau == T{}) return value_=x;
        const T tau=config_.tau;
        const T a=dt >= tau ? T{1}/(T{1}+tau/dt) : (dt/tau)/(T{1}+dt/tau);
        return value_=std::lerp(value_,x,a);
    }
    template<class Rep, class Period> T update(T x, std::chrono::duration<Rep,Period> dt) noexcept {
        return update(x,std::chrono::duration<T>(dt).count());
    }
private:
    config_type config_;
    T value_{};
};
}
