#pragma once
#include <chrono>
#include <cmath>
#include <concepts>
#include "range.hpp"
namespace pidstack {
template<std::floating_point T> struct RateLimiterConfig {
    T rise_rate{}, fall_rate{};
    [[nodiscard]] static constexpr RateLimiterConfig symmetric(T rate) noexcept { return {rate,rate}; }
};
template<std::floating_point T> class RateLimiter {
public:
    using config_type=RateLimiterConfig<T>;
    explicit constexpr RateLimiter(config_type c = {}) noexcept : config_(c) {}
    [[nodiscard]] static bool validate(config_type c) noexcept {
        return std::isfinite(c.rise_rate) && std::isfinite(c.fall_rate) && c.rise_rate>=T{} && c.fall_rate>=T{};
    }
    [[nodiscard]] constexpr config_type config() const noexcept { return config_; }
    bool configure(config_type c) noexcept { if (!validate(c)) return false; config_=c; return true; }
    constexpr void reset(T value = {}) noexcept { value_=value; }
    [[nodiscard]] constexpr Range<T> reachable(T dt) const noexcept {
        return {value_-config_.fall_rate*dt,value_+config_.rise_rate*dt};
    }
    template<class Rep,class Period> [[nodiscard]] Range<T> reachable(std::chrono::duration<Rep,Period> dt) const noexcept {
        return reachable(std::chrono::duration<T>(dt).count());
    }
    constexpr T update(T x,T dt) noexcept { return value_=reachable(dt).clamp(x); }
    template<class Rep,class Period> T update(T x,std::chrono::duration<Rep,Period> dt) noexcept {
        return update(x,std::chrono::duration<T>(dt).count());
    }
private:
    config_type config_;
    T value_{};
};
}
