#include <lidar_undistort/lidar_undistort.h>

// 从帧末往回走。点在时刻 i 的雷达系，先到 IMU 系，乘当时姿态到世界系，
// 再减帧末 IMU 位置、转回帧末姿态，最后变回雷达系。
void undistortToScanEnd(PointCloudXYZI &cloud, const std::vector<Pose6D> &imu_pose, const M3D &lidar_r_wrt_imu,
                        const V3D &lidar_t_wrt_imu, const M3D &rot_end, const V3D &pos_end, ImuRateSource rate_source)
{
  if (cloud.points.size() < 1 || imu_pose.size() < 2) return;

  auto it_pcl = cloud.points.end() - 1;
  const M3D ext_r_ri(lidar_r_wrt_imu.transpose() * rot_end.transpose());
  const V3D ext_r_ext_t(lidar_r_wrt_imu.transpose() * lidar_t_wrt_imu);

  for (auto it_kp = imu_pose.end() - 1; it_kp != imu_pose.begin(); --it_kp)
  {
    const Pose6D &head = *(it_kp - 1);
    const Pose6D &tail = *it_kp;
    const Pose6D &rate = (rate_source == ImuRateSource::IntervalTail) ? tail : head;

    M3D r_imu;
    V3D acc_imu, vel_imu, pos_imu, angvel_avr;
    r_imu << MAT_FROM_ARRAY(head.rot);
    acc_imu << VEC_FROM_ARRAY(rate.acc);
    vel_imu << VEC_FROM_ARRAY(head.vel);
    pos_imu << VEC_FROM_ARRAY(head.pos);
    angvel_avr << VEC_FROM_ARRAY(rate.gyr);

    for (; it_pcl->curvature / double(1000) > head.offset_time; --it_pcl)
    {
      const double dt = it_pcl->curvature / double(1000) - head.offset_time;
      const M3D r_i(r_imu * exp_so3(angvel_avr, dt));
      const V3D t_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - pos_end);
      const V3D p_i(it_pcl->x, it_pcl->y, it_pcl->z);
      // ext_r_ri = R_L^I^T R_end^T，ext_r_ext_t = R_L^I^T t_L^I，预先乘好以免每个点重复算。
      const V3D p_compensate = ext_r_ri * (r_i * (lidar_r_wrt_imu * p_i + lidar_t_wrt_imu) + t_ei) - ext_r_ext_t;

      it_pcl->x = static_cast<float>(p_compensate(0));
      it_pcl->y = static_cast<float>(p_compensate(1));
      it_pcl->z = static_cast<float>(p_compensate(2));

      if (it_pcl == cloud.points.begin()) break;
    }
  }
}
