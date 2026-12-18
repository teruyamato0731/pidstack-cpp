#pragma once
#include <algorithm>
#include <cmath>
#include <concepts>
#include <limits>
namespace pidstack {
template<std::floating_point T> struct Range {
    T lower = -std::numeric_limits<T>::infinity();
    T upper = std::numeric_limits<T>::infinity();
    [[nodiscard]] bool validate() const noexcept {
        return lower <= upper && lower < std::numeric_limits<T>::infinity()
            && upper > -std::numeric_limits<T>::infinity();
    }
    [[nodiscard]] constexpr T clamp(T x) const noexcept { return std::clamp(x, lower, upper); }
    [[nodiscard]] constexpr Range constrain(Range other) const noexcept {
        return {clamp(other.lower), clamp(other.upper)};
    }
};
}
