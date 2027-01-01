#include "common/idle_wait.hpp"

#include <chrono>
#include <thread>

void idleWaitMs(int milliseconds)
{
  if (milliseconds <= 0)
  {
    return;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}
