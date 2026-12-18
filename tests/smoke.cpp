#include <pidstack/pidstack.hpp>

#include <concepts>
#include <type_traits>

namespace pidstack {
template <std::floating_point T>
struct smoke_type {
  using value_type = T;
};
}  // namespace pidstack

static_assert(std::is_same_v<pidstack::smoke_type<float>::value_type, float>);
static_assert(std::is_same_v<pidstack::smoke_type<double>::value_type, double>);

int main() {
  constexpr bool cxx20 = (__cplusplus >= 202002L);
  return cxx20 ? 0 : 1;
}
