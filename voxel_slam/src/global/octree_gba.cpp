#include "global/octree_gba.hpp"

using namespace std;

OctreeGBA::OctreeGBA(int _l, int _w, GbaParams * gba_params)
: layer(_l),
  wdsize_(_w),
  gba_params_(gba_params)
{
  locals.resize(wdsize_);
  worlds.resize(wdsize_);
  for (int i = 0; i < 8; i++)
    leaves[i] = nullptr;
  is_plane = false;
  octo_state_ = 0;

  ref = 255.0 * rand() / (RAND_MAX + 1.0f);
}

OctreeGBA::~OctreeGBA()
{
  for (int i = 0; i < 8; i++)
  {
    delete leaves[i];
    leaves[i] = nullptr;
  }
}

void OctreeGBA::reset(int _l, int _w)
{
  layer = _l;
  wdsize_ = _w;
  locals.clear();
  worlds.clear();
  locals.resize(wdsize_);
  worlds.resize(wdsize_);
  pcr_add_.clear();
  octo_state_ = 0;
  is_plane = false;
  for (int i = 0; i < 8; i++)
    leaves[i] = nullptr;
}

bool OctreeGBA::planeJudge(Eigen::Vector3d & eig_values_)
{
  // return (eig_values_[0] < min_eigen_value);
  return (eig_values_[0] < gba_params_->min_eigen_value &&
          (eig_values_[0] / eig_values_[2]) < gba_params_->eigen_value_array[layer]);
}

void OctreeGBA::push(int ord, Eigen::Vector3d & local, Eigen::Vector3d & world)
{
  locals[ord].push_back(local);
  worlds[ord].push_back(world);
  pcr_add_.push(world);
}

void OctreeGBA::subdivide(vector<OctreeGBA *> & oct_buf)
{
  for (int i = 0; i < wdsize_; i++)
    for (int j = 0; j < locals[i].size(); j++)
    {
      Eigen::Vector3d & pl = locals[i][j];
      Eigen::Vector3d & pw = worlds[i][j];
      int xyz[3] = {0, 0, 0};
      for (int k = 0; k < 3; k++)
        if (pw[k] > voxel_center_[k])
          xyz[k] = 1;
      int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
      if (leaves[leafnum] == nullptr)
      {
        // 优先从对象池复用节点，减少 GBA 递归分配开销
        if (oct_buf.size() > 0)
        {
          leaves[leafnum] = oct_buf.back();
          leaves[leafnum]->reset(layer + 1, wdsize_);
          leaves[leafnum]->gba_params_ = gba_params_;
          oct_buf.pop_back();
        }
        else
        {
          leaves[leafnum] = new OctreeGBA(layer + 1, wdsize_, gba_params_);
        }

        leaves[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
        leaves[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
        leaves[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
        leaves[leafnum]->quater_length_ = quater_length_ / 2;
      }

      leaves[leafnum]->push(i, pl, pw);
    }
}

void OctreeGBA::recut(LidarFactor & vox_opt, vector<OctreeGBA *> & oct_buf)
{
  if (pcr_add_.N <= 10)
    return;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(pcr_add_.cov());
  Eigen::Vector3d eig_value_ = saes.eigenvalues();
  Eigen::Matrix3d eig_vector_ = saes.eigenvectors();
  is_plane = planeJudge(eig_value_);

  if (is_plane)
  {
    if (pcr_add_.N < 10)
      return;

    int exi = 0;
    for (int i = 0; i < wdsize_; i++)
      if (locals[i].size() != 0)
        exi++;
    // 至少两帧观测且退化比合格才推入全局 BA 因子
    if (exi <= 1)
      return;

    if (eig_value_[0] / eig_value_[1] > 0.12)
      return;

    double coe = 1.0;
    // double coe = 1.0 / pcr_add_.N;
    vector<PointCluster> pcrs(wdsize_);
    for (int i = 0; i < wdsize_; i++)
      for (Eigen::Vector3d & v : locals[i])
        pcrs[i].push(v);
    PointCluster pcr_fix_;
    vox_opt.pushVoxel(pcrs, pcr_fix_, coe, eig_value_, eig_vector_, pcr_add_);

    return;
  }
  else if (layer >= gba_params_->max_layer)
  {
    return;
  }
  else
  {
    subdivide(oct_buf);
    octo_state_ = 1;
  }

  for (int i = 0; i < 8; i++)
    if (leaves[i] != nullptr)
      leaves[i]->recut(vox_opt, oct_buf);
}

void OctreeGBA::trasPtr(vector<OctreeGBA *> & oct_buf)
{
  if (octo_state_ == 1)
    for (int i = 0; i < 8; i++)
      if (leaves[i] != nullptr)
      {
        leaves[i]->trasPtr(oct_buf);
        oct_buf.push_back(leaves[i]);
        leaves[i] = nullptr;
      }
}

void OctreeGBA::trasDisplay(pcl::PointCloud<PointType> & pl_send)
{
  if (octo_state_ == 0)
  {
    PointType ap;
    ap.intensity = ref;
    for (int i = 0; i < wdsize_; i++)
      for (Eigen::Vector3d & v : worlds[i])
      {
        ap.x = v[0];
        ap.y = v[1];
        ap.z = v[2];
        pl_send.push_back(ap);
      }
  }
  else
  {
    for (int i = 0; i < 8; i++)
      if (leaves[i] != nullptr)
        leaves[i]->trasDisplay(pl_send);
  }
}

void OctreeGBA::cutVoxel(unordered_map<VoxelLoc, OctreeGBA *> & feat_map,
                         ImuState & xc,
                         pcl::PointCloud<PointType>::Ptr plptr,
                         int win_count_,
                         int wdsize_,
                         GbaParams * gba_params)
{
  for (PointType & ap : plptr->points)
  {
    Eigen::Vector3d local(ap.x, ap.y, ap.z);
    Eigen::Vector3d world = xc.R * local + xc.p;
    float loc[3];
    for (int j = 0; j < 3; j++)
    {
      loc[j] = world[j] / gba_params->voxel_size;
      if (loc[j] < 0)
        loc[j] -= 1;
    }

    VoxelLoc position(loc[0], loc[1], loc[2]);
    auto iter = feat_map.find(position);
    if (iter != feat_map.end())
    {
      iter->second->push(win_count_, local, world);
    }
    else
    {
      OctreeGBA * ot = new OctreeGBA(0, wdsize_, gba_params);
      ot->push(win_count_, local, world);
      ot->voxel_center_[0] = (0.5 + position.x) * gba_params->voxel_size;
      ot->voxel_center_[1] = (0.5 + position.y) * gba_params->voxel_size;
      ot->voxel_center_[2] = (0.5 + position.z) * gba_params->voxel_size;
      ot->quater_length_ = gba_params->voxel_size / 4.0;
      feat_map[position] = ot;
    }
  }
}

/** @brief 根体素均分到线程；各线程独立 LidarFactor，结束后合并 */
void octreeGbaMultiRecut(unordered_map<VoxelLoc, OctreeGBA *> & feat_map,
                         LidarFactor & voxhess,
                         int thd_num_)
{
  vector<vector<OctreeGBA *>> octss(thd_num_);
  vector<LidarFactor> vec_voxhess(thd_num_, voxhess);
  int g_size = feat_map.size();
  vector<thread> mthreads(thd_num_);
  double part = 1.0 * g_size / thd_num_;
  int cnt = 0;
  for (auto iter = feat_map.begin(); iter != feat_map.end(); iter++)
  {
    octss[cnt].push_back(iter->second);
    if (octss[cnt].size() >= part && cnt < thd_num_ - 1)
      cnt++;
  }

  auto recut_func = [](vector<OctreeGBA *> & octs, LidarFactor & voxhess)
  {
    vector<OctreeGBA *> oct_buf;
    for (OctreeGBA * oc : octs)
    {
      oc->recut(voxhess, oct_buf);
      oc->trasPtr(oct_buf);
      delete oc;
      for (OctreeGBA * oct : oct_buf)
      {
        delete oct;
      }
      oct_buf.clear();
    }
  };

  for (int i = 1; i < thd_num_; i++)
    mthreads[i] = thread(recut_func, ref(octss[i]), ref(vec_voxhess[i]));

  for (int i = 0; i < thd_num_; i++)
  {
    if (i == 0)
    {
      recut_func(octss[0], voxhess);
    }
    else
    {
      mthreads[i].join();

      voxhess.plvec_voxels_.insert(voxhess.plvec_voxels_.end(),
                                   vec_voxhess[i].plvec_voxels_.begin(),
                                   vec_voxhess[i].plvec_voxels_.end());
      voxhess.sig_vecs_.insert(voxhess.sig_vecs_.end(), vec_voxhess[i].sig_vecs_.begin(),
                               vec_voxhess[i].sig_vecs_.end());
      voxhess.coeffs_.insert(voxhess.coeffs_.end(), vec_voxhess[i].coeffs_.begin(),
                             vec_voxhess[i].coeffs_.end());
      voxhess.eig_values_.insert(voxhess.eig_values_.end(), vec_voxhess[i].eig_values_.begin(),
                                 vec_voxhess[i].eig_values_.end());
      voxhess.eig_vectors_.insert(voxhess.eig_vectors_.end(), vec_voxhess[i].eig_vectors_.begin(),
                                  vec_voxhess[i].eig_vectors_.end());
      voxhess.pcr_adds_.insert(voxhess.pcr_adds_.end(), vec_voxhess[i].pcr_adds_.begin(),
                               vec_voxhess[i].pcr_adds_.end());
    }
  }
}
