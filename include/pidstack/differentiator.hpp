#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>
namespace pidstack {
template<std::floating_point T> struct DifferentiatorConfig { T tau{}; };
template<std::floating_point T> class Differentiator {
public:
    using config_type = DifferentiatorConfig<T>;
    explicit constexpr Differentiator(config_type c = {}) noexcept : config_(c) {}
    [[nodiscard]] static bool validate(config_type c) noexcept { return std::isfinite(c.tau) && c.tau >= T{}; }
    [[nodiscard]] constexpr config_type config() const noexcept { return config_; }
    bool configure(config_type c) noexcept { if (!validate(c)) return false; config_=c; return true; }
    constexpr void reset(T previous = {}, T derivative = {}) noexcept { previous_=previous; derivative_=derivative; }
    T update(T x,T dt) noexcept {
        const T delta=x-previous_;
        const T tau=config_.tau;
        if (tau == T{}) derivative_=delta/dt;
        else {
            const T scale=std::max(tau,dt);
            const T denominator=tau/scale+dt/scale;
            derivative_=std::fma((tau/scale)/denominator,derivative_,(delta/denominator)/scale);
        }
        previous_=x;
        return derivative_;
    }
    template<class Rep,class Period> T update(T x,std::chrono::duration<Rep,Period> dt) noexcept {
        return update(x,std::chrono::duration<T>(dt).count());
    }
private:
    config_type config_;
    T previous_{}, derivative_{};
};
}
