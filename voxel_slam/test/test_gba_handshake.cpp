#include <atomic>
#include <chrono>
#include <future>
#include <thread>

#include <gtest/gtest.h>

#include "engine/gba_handshake.hpp"

TEST(GbaHandshake, WaitReturnsAfterBottomUpDone)
{
  GbaHandshake handshake;
  std::atomic<bool> running{true};
  handshake.request();

  auto waiter = std::async(std::launch::async, [&]() { return handshake.wait(running); });
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  handshake.complete();

  ASSERT_EQ(waiter.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_TRUE(waiter.get());
}

TEST(GbaHandshake, WaitAbortsWhenEngineStops)
{
  GbaHandshake handshake;
  std::atomic<bool> running{true};
  handshake.request();

  auto waiter = std::async(std::launch::async, [&]() { return handshake.wait(running); });
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  running.store(false);
  handshake.abort();

  ASSERT_EQ(waiter.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_FALSE(waiter.get());
}
