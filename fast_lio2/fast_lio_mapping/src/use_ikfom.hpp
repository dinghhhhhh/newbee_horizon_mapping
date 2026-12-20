#ifndef USE_IKFOM_H
#define USE_IKFOM_H

// FAST-LIO 交给 esekfom::Esekf 的状态、运动模型和雅可比。
// 切空间 23 维，嵌入空间 24 维：重力是 S2，DOF 为 2、DIM 为 3。
// getF 按嵌入维数排列，dfDx 的列按切空间下标排列。下标表见 ikfom/README.md。

#include <ikfom/esekfom.hpp>

typedef mtk::vect<3, double> vect3;
typedef mtk::SO3<double> SO3;
// 模长 9.809，默认沿 x。重力方向用二维切空间更新，大小不估。
typedef mtk::S2<double, 98090, 10000, 1> S2; 
typedef mtk::vect<1, double> vect1;
typedef mtk::vect<2, double> vect2;

MTK_BUILD_MANIFOLD(StateIkfom,
((vect3, pos_))
((SO3, rot_))
((SO3, offset_r_l_i_))
((vect3, offset_t_l_i_))
((vect3, vel_))
((vect3, bg_))
((vect3, ba_))
((S2, grav_))
);

MTK_BUILD_MANIFOLD(InputIkfom,
((vect3, acc_))
((vect3, gyro_))
);

MTK_BUILD_MANIFOLD(ProcessNoiseIkfom,
((vect3, ng_))
((vect3, na_))
((vect3, nbg_))
((vect3, nba_))
);

inline mtk::get_cov<ProcessNoiseIkfom>::type processNoiseCov()
{
	mtk::get_cov<ProcessNoiseIkfom>::type cov = mtk::get_cov<ProcessNoiseIkfom>::type::Zero();
	mtk::setDiagonal<ProcessNoiseIkfom, vect3, 0>(cov, &ProcessNoiseIkfom::ng_, 0.0001);// 0.03
	mtk::setDiagonal<ProcessNoiseIkfom, vect3, 3>(cov, &ProcessNoiseIkfom::na_, 0.0001); // *dt 0.01 0.01 * dt * dt 0.05
	mtk::setDiagonal<ProcessNoiseIkfom, vect3, 6>(cov, &ProcessNoiseIkfom::nbg_, 0.00001); // *dt 0.00001 0.00001 * dt *dt 0.3 //0.001 0.0001 0.01
	mtk::setDiagonal<ProcessNoiseIkfom, vect3, 9>(cov, &ProcessNoiseIkfom::nba_, 0.00001);   //0.001 0.05 0.0001/out 0.01
	return cov;
}

// 连续模型 f(x, u)，24 维，和状态的嵌入维数对齐。
// 0:3 位置导数 = 速度；3:6 姿态导数 = 去零偏角速度；
// 6:12 外参和速度的导数为 0；12:15 速度导数 = R(a - ba) + g；
// 15:24 零偏和重力的导数为 0。输入是原始 IMU，零偏在这里减掉。
inline Eigen::Matrix<double, 24, 1> getF(StateIkfom &s, const InputIkfom &in)
{
	Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
	vect3 omega;
	in.gyro_.boxminus(omega, s.bg_);
	vect3 a_inertial = s.rot_ * (in.acc_-s.ba_); 
	for(int i = 0; i < 3; i++ ){
		res(i) = s.vel_[i];
		res(i + 3) =  omega[i]; 
		res(i + 12) = a_inertial[i] + s.grav_[i]; 
	}
	return res;
}

// f 对误差状态的雅可比，24 行（嵌入）× 23 列（切空间）。
// (0:3, 12:15) 位置对速度是单位阵。
// (12:15, 3:6) 速度对姿态：加速度转到世界系时对右扰动的导数 -R [a]×。
// (12:15, 18:21) 速度对加计零偏 -R。(12:15, 21:23) 速度对重力切空间，用 S2_Mx。
// (3:6, 15:18) 角速度对陀螺零偏 -I。其余块为 0。
inline Eigen::Matrix<double, 24, 23> dfDx(StateIkfom &s, const InputIkfom &in)
{
	Eigen::Matrix<double, 24, 23> cov = Eigen::Matrix<double, 24, 23>::Zero();
	cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
	vect3 acc_unbiased;
	in.acc_.boxminus(acc_unbiased, s.ba_);
	vect3 omega;
	in.gyro_.boxminus(omega, s.bg_);
	cov.template block<3, 3>(12, 3) = -s.rot_.toRotationMatrix()*mtk::hat(acc_unbiased);
	cov.template block<3, 3>(12, 18) = -s.rot_.toRotationMatrix();
	Eigen::Matrix<StateIkfom::scalar, 2, 1> vec = Eigen::Matrix<StateIkfom::scalar, 2, 1>::Zero();
	Eigen::Matrix<StateIkfom::scalar, 3, 2> grav_matrix;
	s.S2_Mx(grav_matrix, vec, 21);
	cov.template block<3, 2>(12, 21) =  grav_matrix; 
	cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity(); 
	return cov;
}


// f 对过程噪声的雅可比。噪声顺序是 ng、na、nbg、nba，各 3 维。
// 角速度吃 ng，速度吃转到世界系的 na，两个零偏直接积分各自的随机游走。
inline Eigen::Matrix<double, 24, 12> dfDw(StateIkfom &s, const InputIkfom &in)
{
	Eigen::Matrix<double, 24, 12> cov = Eigen::Matrix<double, 24, 12>::Zero();
	cov.template block<3, 3>(12, 3) = -s.rot_.toRotationMatrix();
	cov.template block<3, 3>(3, 0) = -Eigen::Matrix3d::Identity();
	cov.template block<3, 3>(15, 6) = Eigen::Matrix3d::Identity();
	cov.template block<3, 3>(18, 9) = Eigen::Matrix3d::Identity();
	return cov;
}

// 四元数转欧拉角，单位是度，只用于日志和打印。奇异点在 pitch = ±90°。
inline vect3 so3ToEuler(const SO3 &orient) 
{
	Eigen::Matrix<double, 3, 1> _ang;
	Eigen::Vector4d q_data = orient.coeffs().transpose();
	//scalar w=orient.coeffs[3], x=orient.coeffs[0], y=orient.coeffs[1], z=orient.coeffs[2];
	double sqw = q_data[3]*q_data[3];
	double sqx = q_data[0]*q_data[0];
	double sqy = q_data[1]*q_data[1];
	double sqz = q_data[2]*q_data[2];
	double unit = sqx + sqy + sqz + sqw; // if normalized is one, otherwise is correction factor
	double test = q_data[3]*q_data[1] - q_data[2]*q_data[0];

	if (test > 0.49999*unit) { // singularity at north pole
	
		_ang << 2 * std::atan2(q_data[0], q_data[3]), M_PI/2, 0;
		double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
		vect3 euler_ang(temp, 3);
		return euler_ang;
	}
	if (test < -0.49999*unit) { // singularity at south pole
		_ang << -2 * std::atan2(q_data[0], q_data[3]), -M_PI/2, 0;
		double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
		vect3 euler_ang(temp, 3);
		return euler_ang;
	}
		
	_ang <<
			std::atan2(2*q_data[0]*q_data[3]+2*q_data[1]*q_data[2] , -sqx - sqy + sqz + sqw),
			std::asin (2*test/unit),
			std::atan2(2*q_data[2]*q_data[3]+2*q_data[1]*q_data[0] , sqx - sqy - sqz + sqw);
	double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
	vect3 euler_ang(temp, 3);
		// euler_ang[0] = roll, euler_ang[1] = pitch, euler_ang[2] = yaw
	return euler_ang;
}

#endif