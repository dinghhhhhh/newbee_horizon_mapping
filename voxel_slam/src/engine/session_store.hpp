/**
 * @file session_store.hpp
 * @brief 多会话扫描、关键帧与描述子库
 */

#ifndef ENGINE_SESSION_STORE_HPP
#define ENGINE_SESSION_STORE_HPP

#include <memory>
#include <string>
#include <vector>

#include "octree.hpp"
#include "scan_pose.hpp"
#include "std_manager.hpp"

class SessionStore
{
public:
  ScanPoseList * scan_poses_ = nullptr;
  KeyframeList * keyframes_ = nullptr;
  std::vector<ScanPoseList *> multimap_scan_poses_;
  std::vector<KeyframeList *> multimap_keyframes_;
  std::vector<std::unique_ptr<StdManager>> std_managers_;
  std::vector<std::string> session_names_;

  SessionStore()
  {
    scan_poses_ = new ScanPoseList();
    keyframes_ = new KeyframeList();
  }

  ~SessionStore()
  {
    for (ScanPoseList * session : multimap_scan_poses_)
    {
      delete session;
    }
    for (KeyframeList * session : multimap_keyframes_)
    {
      delete session;
    }
  }

  SessionStore(const SessionStore &) = delete;
  SessionStore & operator=(const SessionStore &) = delete;
};

#endif  // ENGINE_SESSION_STORE_HPP
