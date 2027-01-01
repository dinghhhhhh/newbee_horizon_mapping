#include <cmath>
#include <vector>

#include <pcl/kdtree/kdtree_flann.h>

#include "loop/plane_icp.hpp"

using namespace std;

bool icpNormal(pcl::PointCloud<PointType> & pl_src,
               pcl::PointCloud<PointType> & pl_tar,
               std::pair<Eigen::Vector3d, Eigen::Matrix3d> & pose,
               double icp_eigval)
{
  pcl::KdTreeFLANN<pcl::PointXYZ> kd_tree;
  pcl::PointCloud<pcl::PointXYZ> input_cloud;
  for (PointType & ap : pl_tar.points)
  {
    pcl::PointXYZ pi;
    pi.x = ap.x;
    pi.y = ap.y;
    pi.z = ap.z;
    input_cloud.push_back(pi);
  }
  kd_tree.setInputCloud(input_cloud.makeShared());

  std::vector<int> point_idx_nkn_search(1);
  std::vector<float> point_nkn_squared_distance(1);

  Eigen::Vector4d paras(0.2, 0.2, 0.5, 3);
  int is_converge = 0;
  int ssize = pl_src.size();
  int match_num = 0;
  Eigen::Matrix3d mat_norm;
  for (int iter_count = 0; iter_count < 20; iter_count++)
  {
    Eigen::Matrix<double, 6, 6> hess;
    hess.setZero();
    Eigen::Matrix<double, 6, 1> jac_t;
    jac_t.setZero();
    double resi = 0;
    match_num = 0;
    mat_norm.setZero();

    for (int i = 0; i < ssize; i++)
    {
      PointType & search_point = pl_src[i];
      Eigen::Vector3d plocal(search_point.x, search_point.y, search_point.z);
      Eigen::Vector3d pi = pose.second * plocal + pose.first;
      pcl::PointXYZ use_search_point;
      use_search_point.x = pi[0];
      use_search_point.y = pi[1];
      use_search_point.z = pi[2];
      Eigen::Vector3d ni(search_point.normal_x, search_point.normal_y, search_point.normal_z);
      ni = pose.second * ni;
      if (kd_tree.nearestKSearch(use_search_point, 1, point_idx_nkn_search,
                                 point_nkn_squared_distance) > 0)
      {
        pcl::PointXYZINormal nearst_point = pl_tar[point_idx_nkn_search[0]];
        Eigen::Vector3d tpi(nearst_point.x, nearst_point.y, nearst_point.z);
        Eigen::Vector3d tni(nearst_point.normal_x, nearst_point.normal_y, nearst_point.normal_z);
        Eigen::Vector3d normal_inc = ni - tni;
        Eigen::Vector3d normal_add = ni + tni;
        double point_to_point_dis = (pi - tpi).norm();
        double point_to_plane = fabs(tni.transpose() * (pi - tpi));
        if ((normal_inc.norm() < paras[0] || normal_add.norm() < paras[1]) &&
            point_to_plane < paras[2] && point_to_point_dis < paras[3])
        {
          double rr = tni.dot(pi - tpi);
          Eigen::Matrix<double, 6, 1> jac;
          jac.head(3) = hat(plocal) * pose.second.transpose() * tni;
          jac.tail(3) = tni;

          hess += jac * jac.transpose();
          jac_t += jac * rr;
          resi += 0.5 * rr * rr;
          match_num++;
          mat_norm += tni * tni.transpose();
        }
      }
    }

    Eigen::Matrix<double, 6, 1> dxi = hess.ldlt().solve(-jac_t);
    pose.second = pose.second * expMap(dxi.head(3));
    pose.first = pose.first + dxi.tail(3);

    if (dxi.head(3).norm() < 1e-3 && dxi.tail(3).norm() < 1e-3)
    {
      if (is_converge)
      {
        break;
      }
      paras << 0.1, 0.1, 0.1, 1;
      is_converge = 1;
    }
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(mat_norm);
  Eigen::Vector3d eig_vec = saes.eigenvalues();
  printf("eigvalue: %lf %lf %lf %d\n", eig_vec[0], eig_vec[1], eig_vec[2], is_converge);
  return eig_vec[0] > icp_eigval && is_converge == 1;
}
