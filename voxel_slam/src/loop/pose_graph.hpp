/**
 * @file pose_graph.hpp
 * @brief 回环位姿图边、GTSAM BetweenFactor 适配与多会话连通
 */

#ifndef LOOP_POSE_GRAPH_HPP
#define LOOP_POSE_GRAPH_HPP

#include <algorithm>
#include <vector>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>

#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

inline void addEdge(int pos1,
                    int pos2,
                    ImuState & x1,
                    ImuState & x2,
                    gtsam::NonlinearFactorGraph & graph,
                    gtsam::noiseModel::Diagonal::shared_ptr odometry_noise)
{
  gtsam::Point3 tt(x1.R.transpose() * (x2.p - x1.p));
  gtsam::Rot3 rr(x1.R.transpose() * x2.R);
  gtsam::NonlinearFactor::shared_ptr factor(
    new gtsam::BetweenFactor<gtsam::Pose3>(pos1, pos2, gtsam::Pose3(rr, tt), odometry_noise));
  graph.push_back(factor);
}

inline void addEdge(int pos1,
                    int pos2,
                    Eigen::Matrix3d & rot,
                    Eigen::Vector3d & tra,
                    gtsam::NonlinearFactorGraph & graph,
                    gtsam::noiseModel::Diagonal::shared_ptr odometry_noise)
{
  gtsam::Point3 tt(tra);
  gtsam::Rot3 rr(rot);
  gtsam::NonlinearFactor::shared_ptr factor(
    new gtsam::BetweenFactor<gtsam::Pose3>(pos1, pos2, gtsam::Pose3(rr, tt), odometry_noise));
  graph.push_back(factor);
}

struct PgoEdge
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  int m1, m2;
  std::vector<int> ids1, ids2;
  PLM(3) rots;
  PLV(3) tras;
  PLV(6) covs;

  PgoEdge(int m1_in,
          int m2_in,
          int id1,
          int id2,
          Eigen::Matrix3d & rot,
          Eigen::Vector3d & tra,
          Eigen::Matrix<double, 6, 1> & v6)
  : m1(m1_in),
    m2(m2_in)
  {
    push(id1, id2, rot, tra, v6);
  }

  void push(int id1,
            int id2,
            Eigen::Matrix3d & rot,
            Eigen::Vector3d & tra,
            Eigen::Matrix<double, 6, 1> & v6)
  {
    ids1.push_back(id1);
    ids2.push_back(id2);
    rots.push_back(rot);
    tras.push_back(tra);
    covs.push_back(v6);
  }

  bool isAdapt(std::vector<int> & maps, std::vector<int> & step)
  {
    bool f1 = false, f2 = false;
    for (int i = 0; i < static_cast<int>(maps.size()); i++)
    {
      if (m1 == maps[i])
      {
        f1 = true;
        step[0] = i;
      }
      if (m2 == maps[i])
      {
        f2 = true;
        step[1] = i;
      }
    }
    return f1 && f2;
  }
};

struct PgoEdges
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::vector<PgoEdge> edges;
  std::vector<std::vector<int>> mates;

  void push(int m1,
            int m2,
            int id1,
            int id2,
            Eigen::Matrix3d & rot,
            Eigen::Vector3d & tra,
            Eigen::Matrix<double, 6, 1> & v6)
  {
    bool is_lack = true;
    for (PgoEdge & e : edges)
    {
      if (e.m1 == m1 && e.m2 == m2)
      {
        is_lack = false;
        e.push(id1, id2, rot, tra, v6);
        break;
      }
    }

    if (is_lack)
    {
      edges.emplace_back(m1, m2, id1, id2, rot, tra, v6);
      int msize = mates.size();
      for (int i = msize; i < m2 + 1; i++)
      {
        mates.emplace_back();
      }
      mates[m1].push_back(m2);
      mates[m2].push_back(m1);
    }
  }

  void connect(int root, std::vector<int> & ids)
  {
    ids.clear();
    ids.push_back(root);
    tras(root, ids);
    std::sort(ids.begin(), ids.end());
  }

  void tras(int ord, std::vector<int> & ids)
  {
    if (ord < static_cast<int>(mates.size()))
    {
      for (int id : mates[ord])
      {
        bool is_exist = false;
        for (int i : ids)
        {
          if (id == i)
          {
            is_exist = true;
            break;
          }
        }
        if (!is_exist)
        {
          ids.push_back(id);
          tras(id, ids);
        }
      }
    }
  }
};

#endif  // LOOP_POSE_GRAPH_HPP
