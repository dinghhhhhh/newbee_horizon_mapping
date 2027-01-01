#include "engine/voxel_slam_engine.hpp"

using namespace std;

void VoxelSlamEngine::buildGraph(gtsam::Values & initial,
                                 gtsam::NonlinearFactorGraph & graph,
                                 int cur_id,
                                 PgoEdges & lp_edges,
                                 gtsam::noiseModel::Diagonal::shared_ptr default_noise,
                                 vector<int> & ids,
                                 vector<int> & stepsizes,
                                 int lpedge_enable)
{
  initial.clear();
  graph = gtsam::NonlinearFactorGraph();
  ids.clear();
  // 收集与 cur_id 连通的会话，并计算全局节点偏移
  lp_edges.connect(cur_id, ids);

  stepsizes.clear();
  stepsizes.push_back(0);
  for (int i = 0; i < ids.size(); i++)
    stepsizes.push_back(stepsizes.back() + multimap_scan_poses_[ids[i]]->size());

  // 各会话内部：插入初值与相邻扫描里程计边
  for (int ii = 0; ii < ids.size(); ii++)
  {
    int bsize = stepsizes[ii], id = ids[ii];
    for (int j = bsize; j < stepsizes[ii + 1]; j++)
    {
      ImuState & xc = multimap_scan_poses_[id]->at(j - bsize)->x;
      gtsam::Pose3 pose3(gtsam::Rot3(xc.R), gtsam::Point3(xc.p));
      initial.insert(j, pose3);
      if (j > bsize)
      {
        gtsam::Vector samv6(6);
        samv6 = multimap_scan_poses_[ids[ii]]->at(j - 1 - bsize)->v6;
        gtsam::noiseModel::Diagonal::shared_ptr v6_noise =
          gtsam::noiseModel::Diagonal::Variances(samv6);
        addEdge(j - 1, j, multimap_scan_poses_[id]->at(j - 1 - bsize)->x,
                multimap_scan_poses_[id]->at(j - bsize)->x, graph, v6_noise);
        // addEdge(j-1, j, multimap_scan_poses_[id]->at(j-1-bsize)->x, multimap_scan_poses_[id]->at(j-bsize)->x, graph, default_noise);
      }
    }
  }

  // 锚定首会话首帧，消除全局自由度
  if (multimap_scan_poses_[ids[0]]->size() != 0)
  {
    int ceil = multimap_scan_poses_[ids[0]]->size();
    // if(ceil > 10) ceil = 10;
    ceil = 1;
    for (int i = 0; i < ceil; i++)
    {
      Eigen::Matrix<double, 6, 1> v6_fixd;
      v6_fixd << 1e-9, 1e-9, 1e-9, 1e-9, 1e-9, 1e-9;
      gtsam::noiseModel::Diagonal::shared_ptr fixd_noise =
        gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_fixd));
      ImuState xf = multimap_scan_poses_[ids[0]]->at(i)->x;
      gtsam::Pose3 pose3 = gtsam::Pose3(gtsam::Rot3(xf.R), gtsam::Point3(xf.p));
      graph.addPrior(i, pose3, fixd_noise);
    }
  }

  // 可选：将跨会话回环边映射到全局节点索引并加入图
  if (lpedge_enable == 1)
    for (PgoEdge & edge : lp_edges.edges)
    {
      vector<int> step(2);
      if (edge.isAdapt(ids, step))
      {
        int mp[2] = {stepsizes[step[0]], stepsizes[step[1]]};
        for (int i = 0; i < edge.rots.size(); i++)
        {
          int id1 = mp[0] + edge.ids1[i];
          int id2 = mp[1] + edge.ids2[i];
          addEdge(id1, id2, edge.rots[i], edge.tras[i], graph, default_noise);
        }
      }
    }
}
