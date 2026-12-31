/**
 * @file idle_wait.hpp
 * @brief 算法线程空闲等待，避免 POSIX sleep 把小数秒截成 0
 */

#ifndef COMMON_IDLE_WAIT_HPP
#define COMMON_IDLE_WAIT_HPP

void idleWaitMs(int milliseconds);

#endif  // COMMON_IDLE_WAIT_HPP
