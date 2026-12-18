#pragma once

#include <algorithm>
#include <cmath>
#include <concepts>
#include <limits>

namespace pidstack {

template <std::floating_point T>
struct Range {
  T lower = -std::numeric_limits<T>::infinity();
  T upper = std::numeric_limits<T>::infinity();

  [[nodiscard]] bool validate() const noexcept {
    return lower <= upper && lower < std::numeric_limits<T>::infinity() &&
           upper > -std::numeric_limits<T>::infinity();
  }

  // Precondition: valid interval and finite input.
  [[nodiscard]] constexpr T clamp(T value) const noexcept {
    return std::clamp(value, lower, upper);
  }

  // Amplitude-priority bounds, NOT a mathematical set intersection.
  // Both operands must be valid. Disjoint intervals collapse to the
  // nearest endpoint of this amplitude interval.
  [[nodiscard]] constexpr Range constrain(Range other) const noexcept {
    return {std::clamp(other.lower, lower, upper),
            std::clamp(other.upper, lower, upper)};
  }
};

}  // namespace pidstack
