#include "io/session_directory.hpp"

#include <filesystem>

std::string normalizeSavePath(const std::string & savepath)
{
  std::string normalized = savepath;
  while (!normalized.empty() && (normalized.back() == ' ' || normalized.back() == '\t'))
  {
    normalized.pop_back();
  }
  if (normalized.empty())
  {
    return normalized;
  }
  if (normalized.back() != '/')
  {
    normalized.push_back('/');
  }
  return normalized;
}

SessionDirectoryStatus prepareSessionDirectory(const std::string & savepath,
                                               const std::string & bagname)
{
  const std::string root = normalizeSavePath(savepath);
  if (root.empty() || bagname.empty())
  {
    return SessionDirectoryStatus::Failed;
  }

  const std::filesystem::path session_dir = std::filesystem::path(root) / bagname;
  std::error_code ec;
  if (std::filesystem::exists(session_dir, ec))
  {
    return ec ? SessionDirectoryStatus::Failed : SessionDirectoryStatus::AlreadyExists;
  }

  // 递归创建，避免 system("mkdir") 在父目录缺失或路径含空格时失败
  if (!std::filesystem::create_directories(session_dir, ec) || ec)
  {
    return SessionDirectoryStatus::Failed;
  }
  return SessionDirectoryStatus::Created;
}
