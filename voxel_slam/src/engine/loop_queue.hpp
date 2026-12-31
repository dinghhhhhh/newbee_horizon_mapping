/**
 * @file loop_queue.hpp
 * @brief LBA 到回环线程的扫描队列
 */

#ifndef ENGINE_LOOP_QUEUE_HPP
#define ENGINE_LOOP_QUEUE_HPP

#include <deque>
#include <mutex>

#include "scan_pose.hpp"

class LoopQueue
{
public:
  void push(ScanPosePtr pose)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    live_.push_back(std::move(pose));
  }

  ScanPosePtr pop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (live_.empty())
    {
      return nullptr;
    }
    ScanPosePtr pose = std::move(live_.front());
    live_.pop_front();
    return pose;
  }

  bool empty()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return live_.empty();
  }

  void swapToTemp()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    temp_.swap(live_);
  }

  std::deque<ScanPosePtr> & live()
  {
    return live_;
  }

  std::deque<ScanPosePtr> & temp()
  {
    return temp_;
  }

  std::mutex & mutex()
  {
    return mutex_;
  }

private:
  std::mutex mutex_;
  std::deque<ScanPosePtr> live_;
  std::deque<ScanPosePtr> temp_;
};

#endif  // ENGINE_LOOP_QUEUE_HPP
