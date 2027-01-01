/**
 * @file map_archive.hpp
 * @brief 地图 / 位姿 / 回环边 / 历史会话地图的文件读写单例接口
 */

#ifndef IO_MAP_ARCHIVE_HPP
#define IO_MAP_ARCHIVE_HPP

#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"
#include "mapping/octree.hpp"
#include "loop/pose_graph.hpp"
#include "loop/scan_pose.hpp"

/**
 * @class MapArchive
 * @brief 离线结果与跨会话边的文件 I/O 单例
 */
class MapArchive
{
public:
  /**
   * @brief 将点云保存为 PCD
   * @param pptr 点云
   * @param xx 当前帧位姿
   * @param count 帧序号（文件名）
   * @param savename 保存目录
   */
  void savePcd(PVecPtr pptr, ImuState & xx, int count, const std::string & savename);

  /**
   * @brief 将扫描位姿序列写入文本（时间戳、位姿、偏置、噪声等）
   */
  void savePose(ScanPoseList & bbuf,
                std::string & fname,
                std::string posename,
                std::string & savepath_);

  /**
   * @brief 多会话回环边读写
   * @param io 0=读 edge.txt，非 0=写
   */
  // The loop clousure edges of multi sessions
  void pgoEdgesIo(PgoEdges & edges,
                  std::vector<std::string> & fnames,
                  int io,
                  std::string & savepath_,
                  std::string & bagname_);

  /** @brief 解析 General.previous_map，格式为 name:jud[,name:jud...] */
  // loading the offline map
  void previousMapNames(const std::string & previous_map,
                        std::vector<std::string> & fnames,
                        std::vector<double> & juds);

  /** @brief 加载历史会话 PCD/位姿，重建关键帧并生成 STD 描述子库 */
  void previousMapRead(std::vector<std::unique_ptr<StdManager>> & std_managers,
                       std::vector<ScanPoseList *> & multimap_scan_poses_,
                       std::vector<KeyframeList *> & multimap_keyframes_,
                       ConfigSetting & config_setting,
                       PgoEdges & edges,
                       int acsize,
                       int mgsize,
                       std::vector<std::string> & fnames,
                       std::vector<double> & juds,
                       std::string & savepath_,
                       int win_size_);
};
#endif  // IO_MAP_ARCHIVE_HPP
