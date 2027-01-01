#include "engine/gba_handshake.hpp"

void GbaHandshake::request()
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = true;
  aborted_ = false;
}

void GbaHandshake::complete()
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = false;
  cv_.notify_all();
}

void GbaHandshake::abort()
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = false;
  aborted_ = true;
  cv_.notify_all();
}

bool GbaHandshake::pending() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_;
}

bool GbaHandshake::wait(const std::atomic<bool> & running)
{
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait(lock, [&]()
           {
             return !pending_ || aborted_ || !running.load();
           });
  return !aborted_ && running.load();
}
