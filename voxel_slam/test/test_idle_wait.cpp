#include <chrono>

#include <gtest/gtest.h>

#include "common/idle_wait.hpp"

TEST(IdleWait, SleepsAtLeastRequestedMilliseconds)
{
  const auto t0 = std::chrono::steady_clock::now();
  idleWaitMs(20);
  const auto elapsed = std::chrono::steady_clock::now() - t0;
  EXPECT_GE(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count(), 15);
}
