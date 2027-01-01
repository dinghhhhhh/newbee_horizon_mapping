#include "mapping/octree.hpp"

using namespace std;

OctoTree::OctoTree(int _l, int _w, VoxelMapParams * map_params, int * mp)
: layer(_l),
  wdsize_(_w),
  octo_state_(0),
  map_params_(map_params),
  mp_(mp)
{
  for (int i = 0; i < 8; i++)
  {
    leaves[i] = nullptr;
  }
  cov_add_.setZero();
}

OctoTree::~OctoTree()
{
  for (int i = 0; i < 8; i++)
  {
    delete leaves[i];
    leaves[i] = nullptr;
  }
  delete sw;
  sw = nullptr;
}

Keyframe::Keyframe(ImuState & _x0)
: x0(_x0),
  exist(0)
{
  plptr.reset(new pcl::PointCloud<PointType>());
}

void Keyframe::generate(pcl::PointCloud<PointType> & pl_send,
                        Eigen::Matrix3d rot,
                        Eigen::Vector3d tra)
{
  Eigen::Vector3d v3;
  for (PointType ap : plptr->points)
  {
    v3 << ap.x, ap.y, ap.z;
    v3 = rot * v3 + tra;
    ap.x = v3[0];
    ap.y = v3[1];
    ap.z = v3[2];
    pl_send.push_back(ap);
  }
}

SlideWindow::SlideWindow(int wdsize_)
{
  pcrs_local_.resize(wdsize_);
  points.resize(wdsize_);
  for (int i = 0; i < wdsize_; i++)
    points[i].reserve(20);
}

void SlideWindow::resize(int wdsize_)
{
  if (points.size() != wdsize_)
  {
    points.resize(wdsize_);
    pcrs_local_.resize(wdsize_);
  }
}

void SlideWindow::clear()
{
  int wdsize_ = points.size();
  for (int i = 0; i < wdsize_; i++)
  {
    points[i].clear();
    pcrs_local_[i].clear();
  }
}
