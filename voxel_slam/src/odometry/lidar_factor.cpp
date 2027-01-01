#include "odometry/lidar_factor.hpp"

using namespace std;

LidarFactor::LidarFactor(int _w)
: win_size_(_w)
{
}

void LidarFactor::pushVoxel(vector<PointCluster> & vec_orig,
                            PointCluster & fix,
                            double coe,
                            Eigen::Vector3d & eig_value_,
                            Eigen::Matrix3d & eig_vector_,
                            PointCluster & pcr_add_)
{
  plvec_voxels_.push_back(vec_orig);
  sig_vecs_.push_back(fix);
  coeffs_.push_back(coe);
  eig_values_.push_back(eig_value_);
  eig_vectors_.push_back(eig_vector_);
  pcr_adds_.push_back(pcr_add_);
}

void LidarFactor::accEvaluate2(const vector<ImuState> & xs,
                               int head,
                               int end,
                               Eigen::MatrixXd & Hess,
                               Eigen::VectorXd & JacT,
                               double & residual)
{
  Hess.setZero();
  JacT.setZero();
  residual = 0;
  vector<PointCluster> sig_tran(win_size_);
  // 使用最小特征值对应的平面法向
  const int kk = 0;

  PLV(3) viRiTuk(win_size_);
  PLM(3) viRiTukukT(win_size_);

  vector<Eigen::Matrix<double, 3, 6>, Eigen::aligned_allocator<Eigen::Matrix<double, 3, 6>>> Auk(
    win_size_);
  Eigen::Matrix3d umumT;

  // 逐体素累积平面特征值残差的 Hessian / Jacobian
  for (int a = head; a < end; a++)
  {
    vector<PointCluster> & sig_orig = plvec_voxels_[a];
    double coe = coeffs_[a];

    // PointCluster sig = sig_vecs_[a];
    // for(int i=0; i<win_size_; i++)
    // if(sig_orig[i].N != 0)
    // {
    //   sig_tran[i].transform(sig_orig[i], xs[i]);
    //   sig += sig_tran[i];
    // }

    // const Eigen::Vector3d &vBar = sig.v / sig.N;
    // Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(sig.P/sig.N - vBar * vBar.transpose());
    // const Eigen::Vector3d &lmbd = saes.eigenvalues();
    // const Eigen::Matrix3d &U = saes.eigenvectors();
    // int NN = sig.N;

    Eigen::Vector3d lmbd = eig_values_[a];
    Eigen::Matrix3d U = eig_vectors_[a];
    int NN = pcr_adds_[a].N;
    Eigen::Vector3d vBar = pcr_adds_[a].v / NN;

    Eigen::Vector3d u[3] = {U.col(0), U.col(1), U.col(2)};
    Eigen::Vector3d & uk = u[kk];
    Eigen::Matrix3d ukukT = uk * uk.transpose();
    umumT.setZero();
    for (int i = 0; i < 3; i++)
      if (i != kk)
        umumT += 2.0 / (lmbd[kk] - lmbd[i]) * u[i] * u[i].transpose();

    for (int i = 0; i < win_size_; i++)
      // for(int i=1; i<win_size_; i++)
      if (sig_orig[i].N != 0)
      {
        Eigen::Matrix3d Pi = sig_orig[i].P;
        Eigen::Vector3d vi = sig_orig[i].v;
        Eigen::Matrix3d Ri = xs[i].R;
        double ni = sig_orig[i].N;

        Eigen::Matrix3d vihat;
        vihat << SKEW_SYM_MATRX(vi);
        Eigen::Vector3d RiTuk = Ri.transpose() * uk;
        Eigen::Matrix3d RiTukhat;
        RiTukhat << SKEW_SYM_MATRX(RiTuk);

        Eigen::Vector3d PiRiTuk = Pi * RiTuk;
        viRiTuk[i] = vihat * RiTuk;
        viRiTukukT[i] = viRiTuk[i] * uk.transpose();

        Eigen::Vector3d ti_v = xs[i].p - vBar;
        double ukTti_v = uk.dot(ti_v);

        Eigen::Matrix3d combo1 = hat(PiRiTuk) + vihat * ukTti_v;
        Eigen::Vector3d combo2 = Ri * vi + ni * ti_v;
        Auk[i].block<3, 3>(0, 0) = (Ri * Pi + ti_v * vi.transpose()) * RiTukhat - Ri * combo1;
        Auk[i].block<3, 3>(0, 3) = combo2 * uk.transpose() + combo2.dot(uk) * i33;
        Auk[i] /= NN;

        const Eigen::Matrix<double, 6, 1> & jjt = Auk[i].transpose() * uk;
        JacT.block<6, 1>(6 * i, 0) += coe * jjt;

        const Eigen::Matrix3d & HRt = 2.0 / NN * (1.0 - ni / NN) * viRiTukukT[i];
        Eigen::Matrix<double, 6, 6> Hb = Auk[i].transpose() * umumT * Auk[i];
        Hb.block<3, 3>(0, 0) += 2.0 / NN * (combo1 - RiTukhat * Pi) * RiTukhat -
                                2.0 / NN / NN * viRiTuk[i] * viRiTuk[i].transpose() -
                                0.5 * hat(jjt.block<3, 1>(0, 0));
        Hb.block<3, 3>(0, 3) += HRt;
        Hb.block<3, 3>(3, 0) += HRt.transpose();
        Hb.block<3, 3>(3, 3) += 2.0 / NN * (ni - ni * ni / NN) * ukukT;

        Hess.block<6, 6>(6 * i, 6 * i) += coe * Hb;
      }

    for (int i = 0; i < win_size_ - 1; i++)
      // for(int i=1; i<win_size_-1; i++)
      if (sig_orig[i].N != 0)
      {
        double ni = sig_orig[i].N;
        for (int j = i + 1; j < win_size_; j++)
          if (sig_orig[j].N != 0)
          {
            double nj = sig_orig[j].N;
            Eigen::Matrix<double, 6, 6> Hb = Auk[i].transpose() * umumT * Auk[j];
            Hb.block<3, 3>(0, 0) += -2.0 / NN / NN * viRiTuk[i] * viRiTuk[j].transpose();
            Hb.block<3, 3>(0, 3) += -2.0 * nj / NN / NN * viRiTukukT[i];
            Hb.block<3, 3>(3, 0) += -2.0 * ni / NN / NN * viRiTukukT[j].transpose();
            Hb.block<3, 3>(3, 3) += -2.0 * ni * nj / NN / NN * ukukT;

            Hess.block<6, 6>(6 * i, 6 * j) += coe * Hb;
          }
      }

    residual += coe * lmbd[kk];
  }

  for (int i = 1; i < win_size_; i++)
    for (int j = 0; j < i; j++)
      Hess.block<6, 6>(6 * i, 6 * j) = Hess.block<6, 6>(6 * j, 6 * i).transpose();
}

void LidarFactor::evaluateOnlyResidual(const vector<ImuState> & xs,
                                       int head,
                                       int end,
                                       double & residual)
{
  residual = 0;
  // vector<PointCluster> sig_tran(win_size_);
  // 第 kk 个特征值（平面性）
  int kk = 0;  // The kk-th lambda value

  // int gps_size = plvec_voxels_.size();
  PointCluster pcr;

  // 变换合并点簇 → 特征分解 → 累加最小特征值残差
  for (int a = head; a < end; a++)
  {
    const vector<PointCluster> & sig_orig = plvec_voxels_[a];
    PointCluster sig = sig_vecs_[a];

    for (int i = 0; i < win_size_; i++)
      if (sig_orig[i].N != 0)
      {
        pcr.transform(sig_orig[i], xs[i]);
        sig += pcr;
      }

    Eigen::Vector3d vBar = sig.v / sig.N;
    // Eigen::Matrix3d cmt = sig.P/sig.N - vBar * vBar.transpose();
    // Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(sig.P - sig.v * vBar.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(sig.P / sig.N - vBar * vBar.transpose());
    Eigen::Vector3d lmbd = saes.eigenvalues();

    // centers[a] = vBar;
    eig_values_[a] = saes.eigenvalues();
    eig_vectors_[a] = saes.eigenvectors();
    pcr_adds_[a] = sig;
    // Ns[a] = sig.N;

    residual += coeffs_[a] * lmbd[kk];
  }
}

void LidarFactor::clear()
{
  sig_vecs_.clear();
  plvec_voxels_.clear();
  eig_values_.clear();
  eig_vectors_.clear();
  pcr_adds_.clear();
  coeffs_.clear();
}

LidarFactor::~LidarFactor()
{
}
