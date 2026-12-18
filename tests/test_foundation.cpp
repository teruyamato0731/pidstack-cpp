#include <gtest/gtest.h>
#include <pidstack/pidstack.hpp>

TEST(FoundationTest, Cxx20) {
  EXPECT_GE(__cplusplus, 202002L);
}
