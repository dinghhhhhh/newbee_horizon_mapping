/**
 * @file session_directory.hpp
 * @brief 会话地图目录：规范化 save_path，并用 filesystem 创建目录
 */

#ifndef IO_SESSION_DIRECTORY_HPP
#define IO_SESSION_DIRECTORY_HPP

#include <string>

/** @brief 会话目录准备结果 */
enum class SessionDirectoryStatus
{
  Created,         // 本次新建成功
  AlreadyExists,   // 目录事先已存在
  Failed           // 路径为空或创建失败
};

/** @brief 去掉多余空白；非空路径保证以 / 结尾 */
std::string normalizeSavePath(const std::string & savepath);

/**
 * @brief 创建 savepath/bagname 会话目录，父目录不存在时一并创建
 * @return Created / AlreadyExists / Failed
 */
SessionDirectoryStatus prepareSessionDirectory(const std::string & savepath,
                                               const std::string & bagname);

#endif  // IO_SESSION_DIRECTORY_HPP
