/**
 * @file gba_handshake.hpp
 * @brief 回环线程与全局建图线程之间的 GBA 握手
 */

#ifndef ENGINE_GBA_HANDSHAKE_HPP
#define ENGINE_GBA_HANDSHAKE_HPP

#include <atomic>
#include <condition_variable>
#include <mutex>

/** @brief 用条件变量完成 gba 请求 / 完成 / 中止，避免忙等和关机死锁 */
class GbaHandshake
{
public:
  void request();
  void complete();
  void abort();
  bool pending() const;

  /** @brief 等到 complete 或 abort；running 变假时视为中止，返回 false */
  bool wait(const std::atomic<bool> & running);

private:
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  bool pending_ = false;
  bool aborted_ = false;
};

#endif  // ENGINE_GBA_HANDSHAKE_HPP
