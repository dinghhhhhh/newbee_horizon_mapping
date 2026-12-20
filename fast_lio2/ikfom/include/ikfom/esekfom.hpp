/*
 *  Copyright (c) 2019--2023, The University of Hong Kong
 *  All rights reserved.
 *
 *  Author: Dongjiao HE <hdj65822@connect.hku.hk>
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Universitaet Bremen nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef ESEKFOM_EKF_HPP
#define ESEKFOM_EKF_HPP


#include <vector>
#include <cstdlib>
#include <omp.h>

#include <boost/bind.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <Eigen/Sparse>

#include <manifold_toolkit/types/vect.hpp>
#include <manifold_toolkit/types/son.hpp>
#include <manifold_toolkit/types/s2.hpp>
#include <manifold_toolkit/start_idx.hpp>
#include <manifold_toolkit/build_manifold.hpp>
#include "util.hpp"

//#define USE_sparse


namespace esekfom {

using namespace Eigen;

//used for iterated error state EKF update
//for the aim to calculate  measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function.
//applied for measurement as a manifold.
template<typename S, typename M, int measurement_noise_dof = M::DOF>
struct ShareDataStruct
{
	bool valid_;
	bool converge_;
	M z_;
	Eigen::Matrix<typename S::scalar, M::DOF, measurement_noise_dof> h_v_;
	Eigen::Matrix<typename S::scalar, M::DOF, S::DOF> h_x_;
	Eigen::Matrix<typename S::scalar, measurement_noise_dof, measurement_noise_dof> r_;
};

//used for iterated error state EKF update
//for the aim to calculate  measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function.
//applied for measurement as an Eigen matrix whose dimension is changing
template<typename T>
struct DynShareDataStruct
{
	bool valid_;
	bool converge_;
	Eigen::Matrix<T, Eigen::Dynamic, 1> z_;
	Eigen::Matrix<T, Eigen::Dynamic, 1> h_;
	Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_v_;
	Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_x_;
	Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> r_;
};

//used for iterated error state EKF update
//for the aim to calculate  measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function.
//applied for measurement as a dynamic manifold whose dimension or type is changing
template<typename T>
struct DynRuntimeShareDataStruct
{
	bool valid_;
	bool converge_;
	//Z z;
	Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_v_;
	Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_x_;
	Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> r_;
};

template<typename state, int process_noise_dof, typename input = state, typename measurement=state, int measurement_noise_dof=0>
class Esekf{

	typedef Esekf self;
	enum Dimension {
		StateDof = state::DOF,
		StateDim = state::DIM,
		MeasurementDof = measurement::DOF
	};

public:
	
	typedef typename state::scalar scalar_type;
	typedef Matrix<scalar_type, StateDof, StateDof> cov;
	typedef Matrix<scalar_type, StateDim, StateDof> cov_;
	typedef SparseMatrix<scalar_type> spMt;
	typedef Matrix<scalar_type, StateDof, 1> vectorized_state;
	typedef Matrix<scalar_type, StateDim, 1> flatted_state;
	typedef flatted_state processModel(state &, const input &);
	typedef Eigen::Matrix<scalar_type, StateDim, StateDof> processMatrix1(state &, const input &);
	typedef Eigen::Matrix<scalar_type, StateDim, process_noise_dof> processMatrix2(state &, const input &);
	typedef Eigen::Matrix<scalar_type, process_noise_dof, process_noise_dof> processnoisecovariance;
	typedef measurement measurementModel(state &, bool &);
	typedef measurement measurementModel_share(state &, ShareDataStruct<state, measurement, measurement_noise_dof> &);
	typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, 1> measurementModel_dyn(state &, bool &);
	//typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, 1> measurementModel_dyn_share(state &,  DynShareDataStruct<scalar_type> &);
	typedef void measurementModel_dyn_share(state &,  DynShareDataStruct<scalar_type> &);
	typedef Eigen::Matrix<scalar_type ,MeasurementDof, StateDof> measurementMatrix1(state &, bool&);
	typedef Eigen::Matrix<scalar_type , Eigen::Dynamic, StateDof> measurementMatrix1_dyn(state &, bool&);
	typedef Eigen::Matrix<scalar_type ,MeasurementDof, measurement_noise_dof> measurementMatrix2(state &, bool&);
	typedef Eigen::Matrix<scalar_type ,Eigen::Dynamic, Eigen::Dynamic> measurementMatrix2_dyn(state &, bool&);
	typedef Eigen::Matrix<scalar_type, measurement_noise_dof, measurement_noise_dof> measurementnoisecovariance;
	typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> measurementnoisecovariance_dyn;

	Esekf(const state &x = state(),
		const cov  &P = cov::Identity()): x_(x), p_(P){
	#ifdef USE_sparse
		SparseMatrix<scalar_type> ref(StateDof, StateDof);
		ref.setIdentity();
		l_ = ref;
		f_x_2_ = ref;
		f_x_1_ = ref;
	#endif
	};

	//receive system-specific models and their differentions.
	//for measurement as a manifold.
	void init(processModel f_in, processMatrix1 f_x_in, processMatrix2 f_w_in, measurementModel h_in, measurementMatrix1 h_x_in, measurementMatrix2 h_v_in, int maximum_iteration, scalar_type limit_vector[StateDof])
	{
		f_ = f_in;
		f_x_ = f_x_in;
		f_w_ = f_w_in;
		h_ = h_in;
		h_x_ = h_x_in;
		h_v_ = h_v_in;

		maximum_iter_ = maximum_iteration;
		for(int i=0; i<StateDof; i++)
		{
			limit_[i] = limit_vector[i];
		}

		x_.build_S2_state();
		x_.build_SO3_state();
		x_.build_vect_state();
	}

	//receive system-specific models and their differentions.
	//for measurement as an Eigen matrix whose dimention is chaing.
	void initDyn(processModel f_in, processMatrix1 f_x_in, processMatrix2 f_w_in, measurementModel_dyn h_in, measurementMatrix1_dyn h_x_in, measurementMatrix2_dyn h_v_in, int maximum_iteration, scalar_type limit_vector[StateDof])
	{
		f_ = f_in;
		f_x_ = f_x_in;
		f_w_ = f_w_in;
		h_dyn_ = h_in;
		h_x_dyn_ = h_x_in;
		h_v_dyn_ = h_v_in;


		maximum_iter_ = maximum_iteration;
		for(int i=0; i<StateDof; i++)
		{
			limit_[i] = limit_vector[i];
		}
		
		x_.build_S2_state();
		x_.build_SO3_state();
		x_.build_vect_state();
	}

	//receive system-specific models and their differentions.
	//for measurement as a dynamic manifold whose dimension or type is changing.
	void initDynRuntime(processModel f_in, processMatrix1 f_x_in, processMatrix2 f_w_in, measurementMatrix1_dyn h_x_in, measurementMatrix2_dyn h_v_in, int maximum_iteration, scalar_type limit_vector[StateDof])
	{
		f_ = f_in;
		f_x_ = f_x_in;
		f_w_ = f_w_in;
		h_x_dyn_ = h_x_in;
		h_v_dyn_ = h_v_in;

		maximum_iter_ = maximum_iteration;
		for(int i=0; i<StateDof; i++)
		{
			limit_[i] = limit_vector[i];
		}

		x_.build_S2_state();
		x_.build_SO3_state();
		x_.build_vect_state();
	}

	//receive system-specific models and their differentions
	//for measurement as a manifold.
	//calculate  measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function (h_share_in).
	void initShare(processModel f_in, processMatrix1 f_x_in, processMatrix2 f_w_in, measurementModel_share h_share_in, int maximum_iteration, scalar_type limit_vector[StateDof])
	{
		f_ = f_in;
		f_x_ = f_x_in;
		f_w_ = f_w_in;
		h_share_ = h_share_in;

		maximum_iter_ = maximum_iteration;
		for(int i=0; i<StateDof; i++)
		{
			limit_[i] = limit_vector[i];
		}

		x_.build_S2_state();
		x_.build_SO3_state();
		x_.build_vect_state();
	}

	//receive system-specific models and their differentions
	//for measurement as an Eigen matrix whose dimension is changing.
	//calculate  measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function (h_dyn_share_in).
	void initDynShare(processModel f_in, processMatrix1 f_x_in, processMatrix2 f_w_in, measurementModel_dyn_share h_dyn_share_in, int maximum_iteration, scalar_type limit_vector[StateDof])
	{
		f_ = f_in;
		f_x_ = f_x_in;
		f_w_ = f_w_in;
		h_dyn_share_ = h_dyn_share_in;

		maximum_iter_ = maximum_iteration;
		for(int i=0; i<StateDof; i++)
		{
			limit_[i] = limit_vector[i];
		}

		x_.build_S2_state();
		x_.build_SO3_state();
		x_.build_vect_state();
	}


	//receive system-specific models and their differentions
	//for measurement as a dynamic manifold whose dimension  or type is changing.
	//calculate  measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function (h_dyn_share_in).
	//for any scenarios where it is needed
	void initDynRuntimeShare(processModel f_in, processMatrix1 f_x_in, processMatrix2 f_w_in, int maximum_iteration, scalar_type limit_vector[StateDof])
	{
		f_ = f_in;
		f_x_ = f_x_in;
		f_w_ = f_w_in;

		maximum_iter_ = maximum_iteration;
		for(int i=0; i<StateDof; i++)
		{
			limit_[i] = limit_vector[i];
		}

		x_.build_S2_state();
		x_.build_SO3_state();
		x_.build_vect_state();
	}

	// iterated error state EKF propogation
	void predict(double &dt, processnoisecovariance &Q, const input &i_in){
		flatted_state f_flat = f_(x_, i_in);
		cov_ f_x = f_x_(x_, i_in);
		cov f_x_final;

		Matrix<scalar_type, StateDim, process_noise_dof> f_w = f_w_(x_, i_in);
		Matrix<scalar_type, StateDof, process_noise_dof> f_w_final;
		state x_before = x_;
		x_.oplus(f_flat, dt);

		f_x1_ = cov::Identity();
		for (std::vector<std::pair<std::pair<int, int>, int> >::iterator it = x_.vect_state.begin(); it != x_.vect_state.end(); it++) {
			int idx = (*it).first.first;
			int dim = (*it).first.second;
			int dof = (*it).second;
			for(int i = 0; i < StateDof; i++){
				for(int j=0; j<dof; j++)
				{f_x_final(idx+j, i) = f_x(dim+j, i);}	
			}
			for(int i = 0; i < process_noise_dof; i++){
				for(int j=0; j<dof; j++)
				{f_w_final(idx+j, i) = f_w(dim+j, i);}
			}
		}
		Matrix<scalar_type, 3, 3> res_temp_so3;
		mtk::vect<3, scalar_type> seg_so3;
		for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
			int idx = (*it).first;
			int dim = (*it).second;
			for(int i = 0; i < 3; i++){
				seg_so3(i) = -1 * f_flat(dim + i) * dt;
			}
			mtk::SO3<scalar_type> res;
			res.w() = mtk::exp<scalar_type, 3>(res.vec(), seg_so3, scalar_type(1/2));
		#ifdef USE_sparse
			res_temp_so3 = res.toRotationMatrix();
			for(int i = 0; i < 3; i++){
				for(int j = 0; j < 3; j++){
					f_x_1_.coeffRef(idx + i, idx + j) = res_temp_so3(i, j);
				}
			}
		#else
			f_x1_.template block<3, 3>(idx, idx) = res.toRotationMatrix();
		#endif			
			res_temp_so3 = mtk::A_matrix(seg_so3);
			for(int i = 0; i < StateDof; i++){
				f_x_final. template block<3, 1>(idx, i) = res_temp_so3 * (f_x. template block<3, 1>(dim, i));	
			}
			for(int i = 0; i < process_noise_dof; i++){
				f_w_final. template block<3, 1>(idx, i) = res_temp_so3 * (f_w. template block<3, 1>(dim, i));
			}
		}
		
		
		Matrix<scalar_type, 2, 3> res_temp_s2;
		Matrix<scalar_type, 2, 2> res_temp_s2_2;
		mtk::vect<3, scalar_type> seg_s2;
		for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
			int idx = (*it).first;
			int dim = (*it).second;
			for(int i = 0; i < 3; i++){
				seg_s2(i) = f_flat(dim + i) * dt;
			}
			mtk::vect<2, scalar_type> vec = mtk::vect<2, scalar_type>::Zero();
			mtk::SO3<scalar_type> res;
			res.w() = mtk::exp<scalar_type, 3>(res.vec(), seg_s2, scalar_type(1/2));
			Eigen::Matrix<scalar_type, 2, 3> Nx;
			Eigen::Matrix<scalar_type, 3, 2> Mx;
			x_.S2_Nx_yy(Nx, idx);
			x_before.S2_Mx(Mx, vec, idx);
		#ifdef USE_sparse
			res_temp_s2_2 = Nx * res.toRotationMatrix() * Mx;
			for(int i = 0; i < 2; i++){
				for(int j = 0; j < 2; j++){
					f_x_1_.coeffRef(idx + i, idx + j) = res_temp_s2_2(i, j);
				}
			}
		#else
			f_x1_.template block<2, 2>(idx, idx) = Nx * res.toRotationMatrix() * Mx;
		#endif

			Eigen::Matrix<scalar_type, 3, 3> x_before_hat;
			x_before.S2_hat(x_before_hat, idx);
			res_temp_s2 = -Nx * res.toRotationMatrix() * x_before_hat*mtk::A_matrix(seg_s2).transpose();
			
			for(int i = 0; i < StateDof; i++){
				f_x_final. template block<2, 1>(idx, i) = res_temp_s2 * (f_x. template block<3, 1>(dim, i));
				
			}
			for(int i = 0; i < process_noise_dof; i++){
				f_w_final. template block<2, 1>(idx, i) = res_temp_s2 * (f_w. template block<3, 1>(dim, i));
			}
		}
	
	#ifdef USE_sparse
		f_x_1_.makeCompressed();
		spMt f_x2 = f_x_final.sparseView();
		spMt f_w1 = f_w_final.sparseView();
		spMt xp = f_x_1_ + f_x2 * dt;
		p_ = xp * p_ * xp.transpose() + (f_w1 * dt) * Q * (f_w1 * dt).transpose();
	#else
		f_x1_ += f_x_final * dt;
		p_ = (f_x1_) * p_ * (f_x1_).transpose() + (dt * f_w_final) * Q * (dt * f_w_final).transpose();
	#endif
	}

	//iterated error state EKF update for measurement as a manifold.
	void updateIterated(measurement& z, measurementnoisecovariance &R) {
		
		if(!(is_same<typename measurement::scalar, scalar_type>())){
			std::cerr << "the scalar type of measurment must be the same as the state" << std::endl;
			std::exit(100);
		}
		int t = 0;
		bool converg = true;   
		bool valid = true;    
		state x_propagated = x_;
		cov p_propagated = p_;
		
		for(int i=-1; i<maximum_iter_; i++)
		{
			vectorized_state dx, dx_new;
			x_.boxminus(dx, x_propagated);
			dx_new = dx;
		#ifdef USE_sparse
			spMt h_x = h_x_(x_, valid).sparseView();
			spMt h_v = h_v_(x_, valid).sparseView();
			spMt r_view = R.sparseView();
		#else
			Matrix<scalar_type, MeasurementDof, StateDof> h_x = h_x_(x_, valid);
			Matrix<scalar_type, MeasurementDof, Eigen::Dynamic> h_v = h_v_(x_, valid);
		#endif	
			if(! valid)
			{
				continue; 
			}

			p_ = p_propagated;
			
			Matrix<scalar_type, 3, 3> res_temp_so3;
			mtk::vect<3, scalar_type> seg_so3;
			for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 3; i++){
					seg_so3(i) = dx(idx+i);
				}

				res_temp_so3 = A_matrix(seg_so3).transpose();
				dx_new.template block<3, 1>(idx, 0) = res_temp_so3 * dx.template block<3, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 3>(i, idx) =(p_. template block<1, 3>(i, idx)) *  res_temp_so3.transpose();	
				}
			}
		
		
			Matrix<scalar_type, 2, 2> res_temp_s2;
			mtk::vect<2, scalar_type> seg_s2;
			for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 2; i++){
					seg_s2(i) = dx(idx + i);
				}
				
				Eigen::Matrix<scalar_type, 2, 3> Nx;
				Eigen::Matrix<scalar_type, 3, 2> Mx;
				x_.S2_Nx_yy(Nx, idx);
				x_propagated.S2_Mx(Mx, seg_s2, idx);
				res_temp_s2 = Nx * Mx; 
				dx_new.template block<2, 1>(idx, 0) = res_temp_s2 * dx.template block<2, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
				}
			}

			Matrix<scalar_type, StateDof, MeasurementDof> k;
			if(StateDof > MeasurementDof)
			{
			#ifdef USE_sparse
				Matrix<scalar_type, MeasurementDof, MeasurementDof> k_temp = h_x * p_ * h_x.transpose();
				spMt r_temp = h_v * r_view * h_v.transpose();
				k_temp += r_temp;
				k = p_ * h_x.transpose() * k_temp.inverse();
			#else
				k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose() + h_v * R * h_v.transpose()).inverse();
			#endif
			}
			else
			{
			#ifdef USE_sparse
				measurementnoisecovariance b = measurementnoisecovariance::Identity();
				Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>, Eigen::COLAMDOrdering<int>> solver; 
				solver.compute(r_view);
				measurementnoisecovariance r_in_temp = solver.solve(b);
				spMt r_in = r_in_temp.sparseView();
				spMt k_temp = h_x.transpose() * r_in * h_x;
				cov p_temp = p_.inverse();
				p_temp += k_temp;
				k = p_temp.inverse() * h_x.transpose() * r_in;
			#else
				measurementnoisecovariance r_in = (h_v*R*h_v.transpose()).inverse();
				k = (h_x.transpose() * r_in * h_x + p_.inverse()).inverse() * h_x.transpose() * r_in;
			#endif 
			}
			Matrix<scalar_type, MeasurementDof, 1> innovation; 
			z.boxminus(innovation, h_(x_, valid));
			cov k_x = k * h_x;
			Matrix<scalar_type, StateDof, 1> dx_step = k * innovation + (k_x  - Matrix<scalar_type, StateDof, StateDof>::Identity()) * dx_new;
        	state x_before = x_;
			x_.boxplus(dx_step);

			converg = true;
			for(int i = 0; i < StateDof ; i++)
			{
				if(std::fabs(dx_step[i]) > limit_[i])
				{
					converg = false;
					break;
				}
			}

			if(converg) t++;
	        
			if(t > 1 || i == maximum_iter_ - 1)
			{
				p_left_ = p_;
		
				Matrix<scalar_type, 3, 3> res_temp_so3;
				mtk::vect<3, scalar_type> seg_so3;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
					int idx = (*it).first;
					for(int i = 0; i < 3; i++){
						seg_so3(i) = dx_step(i + idx);
					}
					res_temp_so3 = A_matrix(seg_so3).transpose();
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i)); 
					}
					if(StateDof > MeasurementDof)
					{
						for(int i = 0; i < MeasurementDof; i++){
							k. template block<3, 1>(idx, i) = res_temp_so3 * (k. template block<3, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<3, 1>(idx, i) = res_temp_so3 * (k_x. template block<3, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 3>(i, idx) = (p_left_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
						p_. template block<1, 3>(i, idx) = (p_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
					}
				}

				Matrix<scalar_type, 2, 2> res_temp_s2;
				mtk::vect<2, scalar_type> seg_s2;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
					int idx = (*it).first;
			
					for(int i = 0; i < 2; i++){
						seg_s2(i) = dx_step(i + idx);
					}
			
					Eigen::Matrix<scalar_type, 2, 3> Nx;
					Eigen::Matrix<scalar_type, 3, 2> Mx;
					x_.S2_Nx_yy(Nx, idx);
					x_propagated.S2_Mx(Mx, seg_s2, idx);
					res_temp_s2 = Nx * Mx; 
		
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i)); 
					}
					if(StateDof > MeasurementDof)
					{
						for(int i = 0; i < MeasurementDof; i++){
							k. template block<2, 1>(idx, i) = res_temp_s2 * (k. template block<2, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<2, 1>(idx, i) = res_temp_s2 * (k_x. template block<2, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 2>(i, idx) = (p_left_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
						p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
					}
				}
				if(StateDof > MeasurementDof)
				{
					p_ = p_left_ - k * h_x * p_;
				}
				else
				{
					p_ = p_left_ - k_x * p_;
				}
				return;
			}
		}
	}

	//iterated error state EKF update for measurement as a manifold.
	//calculate measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function.
	void updateIteratedShare() {
		
		if(!(is_same<typename measurement::scalar, scalar_type>())){
			std::cerr << "the scalar type of measurment must be the same as the state" << std::endl;
			std::exit(100);
		}

		int t = 0;
		ShareDataStruct<state, measurement, measurement_noise_dof> share;
		share.valid_ = true;
		share.converge_ = true;
		state x_propagated = x_;
		cov p_propagated = p_;
		
		for(int i=-1; i<maximum_iter_; i++)
		{
			vectorized_state dx, dx_new;
			x_.boxminus(dx, x_propagated);
			dx_new = dx;
			measurement h = h_share_(x_, share);
			measurement z = share.z_;
			measurementnoisecovariance r = share.r_;
		#ifdef USE_sparse
			spMt h_x = share.h_x_.sparseView();
			spMt h_v = share.h_v_.sparseView();
			spMt r_view = share.r_.sparseView();
		#else
			Matrix<scalar_type, MeasurementDof, StateDof> h_x = share.h_x_;
			Matrix<scalar_type, MeasurementDof, Eigen::Dynamic> h_v = share.h_v_;
		#endif	
			if(! share.valid_)
			{
				continue; 
			}

			p_ = p_propagated;
			
			Matrix<scalar_type, 3, 3> res_temp_so3;
			mtk::vect<3, scalar_type> seg_so3;
			for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 3; i++){
					seg_so3(i) = dx(idx+i);
				}

				res_temp_so3 = A_matrix(seg_so3).transpose();
				dx_new.template block<3, 1>(idx, 0) = res_temp_so3 * dx.template block<3, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 3>(i, idx) =(p_. template block<1, 3>(i, idx)) *  res_temp_so3.transpose();	
				}
			}
		
		
			Matrix<scalar_type, 2, 2> res_temp_s2;
			mtk::vect<2, scalar_type> seg_s2;
			for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 2; i++){
					seg_s2(i) = dx(idx + i);
				}
				
				Eigen::Matrix<scalar_type, 2, 3> Nx;
				Eigen::Matrix<scalar_type, 3, 2> Mx;
				x_.S2_Nx_yy(Nx, idx);
				x_propagated.S2_Mx(Mx, seg_s2, idx);
				res_temp_s2 = Nx * Mx; 
				dx_new.template block<2, 1>(idx, 0) = res_temp_s2 * dx.template block<2, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
				}
			}

			Matrix<scalar_type, StateDof, MeasurementDof> k;
			if(StateDof > MeasurementDof)
			{
			#ifdef USE_sparse
				Matrix<scalar_type, MeasurementDof, MeasurementDof> k_temp = h_x * p_ * h_x.transpose();
				spMt r_temp = h_v * r_view * h_v.transpose();
				k_temp += r_temp;
				k = p_ * h_x.transpose() * k_temp.inverse();
			#else
				k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose() + h_v * r * h_v.transpose()).inverse();
			#endif
			}
			else
			{
			#ifdef USE_sparse
				measurementnoisecovariance b = measurementnoisecovariance::Identity();
				Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>, Eigen::COLAMDOrdering<int>> solver; 
				solver.compute(r_view);
				measurementnoisecovariance r_in_temp = solver.solve(b);
				spMt r_in = r_in_temp.sparseView();
				spMt k_temp = h_x.transpose() * r_in * h_x;
				cov p_temp = p_.inverse();
				p_temp += k_temp;
				k = p_temp.inverse() * h_x.transpose() * r_in;
			#else
				measurementnoisecovariance r_in = (h_v*r*h_v.transpose()).inverse();
				k = (h_x.transpose() * r_in * h_x + p_.inverse()).inverse() * h_x.transpose() * r_in;
			#endif 
			}
			Matrix<scalar_type, MeasurementDof, 1> innovation; 
			z.boxminus(innovation, h);
			cov k_x = k * h_x;
			Matrix<scalar_type, StateDof, 1> dx_step = k * innovation + (k_x  - Matrix<scalar_type, StateDof, StateDof>::Identity()) * dx_new;
        	state x_before = x_;
			x_.boxplus(dx_step);

			share.converge_ = true;
			for(int i = 0; i < StateDof ; i++)
			{
				if(std::fabs(dx_step[i]) > limit_[i])
				{
					share.converge_ = false;
					break;
				}
			}

			if(share.converge_) t++;
	        
			if(t > 1 || i == maximum_iter_ - 1)
			{
				p_left_ = p_;
		
				Matrix<scalar_type, 3, 3> res_temp_so3;
				mtk::vect<3, scalar_type> seg_so3;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
					int idx = (*it).first;
					for(int i = 0; i < 3; i++){
						seg_so3(i) = dx_step(i + idx);
					}
					res_temp_so3 = A_matrix(seg_so3).transpose();
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i)); 
					}
					if(StateDof > MeasurementDof)
					{
						for(int i = 0; i < MeasurementDof; i++){
							k. template block<3, 1>(idx, i) = res_temp_so3 * (k. template block<3, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<3, 1>(idx, i) = res_temp_so3 * (k_x. template block<3, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 3>(i, idx) = (p_left_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
						p_. template block<1, 3>(i, idx) = (p_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
					}
				}

				Matrix<scalar_type, 2, 2> res_temp_s2;
				mtk::vect<2, scalar_type> seg_s2;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
					int idx = (*it).first;
			
					for(int i = 0; i < 2; i++){
						seg_s2(i) = dx_step(i + idx);
					}
			
					Eigen::Matrix<scalar_type, 2, 3> Nx;
					Eigen::Matrix<scalar_type, 3, 2> Mx;
					x_.S2_Nx_yy(Nx, idx);
					x_propagated.S2_Mx(Mx, seg_s2, idx);
					res_temp_s2 = Nx * Mx; 
		
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i)); 
					}
					if(StateDof > MeasurementDof)
					{
						for(int i = 0; i < MeasurementDof; i++){
							k. template block<2, 1>(idx, i) = res_temp_s2 * (k. template block<2, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<2, 1>(idx, i) = res_temp_s2 * (k_x. template block<2, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 2>(i, idx) = (p_left_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
						p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
					}
				}
				if(StateDof > MeasurementDof)
				{
					p_ = p_left_ - k * h_x * p_;
				}
				else
				{
					p_ = p_left_ - k_x * p_;
				}
				return;
			}
		}
	}

	//iterated error state EKF update for measurement as an Eigen matrix whose dimension is changing.
	void updateIteratedDyn(Eigen::Matrix<scalar_type, Eigen::Dynamic, 1> z, measurementnoisecovariance_dyn R) {
	
		int t = 0;
		bool valid = true;
		bool converg = true;
		state x_propagated = x_;
		cov p_propagated = p_;
		int dof_measurement;
		int dof_measurement_noise = R.rows();
		for(int i=-1; i<maximum_iter_; i++)
		{
			valid = true;
		#ifdef USE_sparse
			spMt h_x = h_x_dyn_(x_, valid).sparseView();
			spMt h_v = h_v_dyn_(x_, valid).sparseView();
			spMt r_view = R.sparseView();
		#else
			Matrix<scalar_type, Eigen::Dynamic, StateDof> h_x = h_x_dyn_(x_, valid);
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_v = h_v_dyn_(x_, valid);
		#endif	
			Matrix<scalar_type, Eigen::Dynamic, 1> h_pred = h_dyn_(x_, valid);
			dof_measurement = h_pred.rows();
			vectorized_state dx, dx_new;
			x_.boxminus(dx, x_propagated);
			dx_new = dx;
			if(! valid)
			{
				continue; 
			}

			p_ = p_propagated;
			Matrix<scalar_type, 3, 3> res_temp_so3;
			mtk::vect<3, scalar_type> seg_so3;
			for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 3; i++){
					seg_so3(i) = dx(idx+i);
				}

				res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
				dx_new.template block<3, 1>(idx, 0) = res_temp_so3 * dx_new.template block<3, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 3>(i, idx) =(p_. template block<1, 3>(i, idx)) *  res_temp_so3.transpose();	
				}
			}
		
			Matrix<scalar_type, 2, 2> res_temp_s2;
			mtk::vect<2, scalar_type> seg_s2;
			for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 2; i++){
					seg_s2(i) = dx(idx + i);
				}

				Eigen::Matrix<scalar_type, 2, 3> Nx;
				Eigen::Matrix<scalar_type, 3, 2> Mx;
				x_.S2_Nx_yy(Nx, idx);
				x_propagated.S2_Mx(Mx, seg_s2, idx);
				res_temp_s2 = Nx * Mx; 
				dx_new.template block<2, 1>(idx, 0) = res_temp_s2 * dx_new.template block<2, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
				}
			}

			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k;
			if(StateDof > dof_measurement)
			{
				#ifdef USE_sparse
				Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k_temp = h_x * p_ * h_x.transpose();
				spMt r_temp = h_v * r_view * h_v.transpose();
				k_temp += r_temp;
				k = p_ * h_x.transpose() * k_temp.inverse();
			#else
				k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose() + h_v * R * h_v.transpose()).inverse();
			#endif
			}
			else
			{
			#ifdef USE_sparse
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Identity(dof_measurement_noise, dof_measurement_noise);
				Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>, Eigen::COLAMDOrdering<int>> solver; 
				solver.compute(r_view);
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in_temp = solver.solve(b);
				spMt r_in = r_in_temp.sparseView();
				spMt k_temp = h_x.transpose() * r_in * h_x;
				cov p_temp = p_.inverse();
				p_temp += k_temp;
				k = p_temp.inverse() * h_x.transpose() * r_in;
			#else
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in = (h_v*R*h_v.transpose()).inverse();
				k = (h_x.transpose() * r_in * h_x + p_.inverse()).inverse() * h_x.transpose() * r_in;
			#endif 
			}
			cov k_x = k * h_x;
			Matrix<scalar_type, StateDof, 1> dx_step = k * (z - h_pred) + (k_x - Matrix<scalar_type, StateDof, StateDof>::Identity()) * dx_new; 
			state x_before = x_;
			x_.boxplus(dx_step);
			converg = true;
			for(int i = 0; i < StateDof ; i++)
			{
				if(std::fabs(dx_step[i]) > limit_[i])
				{
					converg = false;
					break;
				}
			}
			if(converg) t++;
			if(t > 1 || i == maximum_iter_ - 1)
			{
				p_left_ = p_;
				std::cout << "iteration time:" << t << "," << i << std::endl;
		
				Matrix<scalar_type, 3, 3> res_temp_so3;
				mtk::vect<3, scalar_type> seg_so3;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
					int idx = (*it).first;
					for(int i = 0; i < 3; i++){
						seg_so3(i) = dx_step(i + idx);
					}
					res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<3, 1>(idx, i) = res_temp_so3 * (k. template block<3, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<3, 1>(idx, i) = res_temp_so3 * (k_x. template block<3, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 3>(i, idx) = (p_left_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
						p_. template block<1, 3>(i, idx) = (p_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
					}
				}

				Matrix<scalar_type, 2, 2> res_temp_s2;
				mtk::vect<2, scalar_type> seg_s2;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
					int idx = (*it).first;
			
					for(int i = 0; i < 2; i++){
						seg_s2(i) = dx_step(i + idx);
					}
			
					Eigen::Matrix<scalar_type, 2, 3> Nx;
					Eigen::Matrix<scalar_type, 3, 2> Mx;
					x_.S2_Nx_yy(Nx, idx);
					x_propagated.S2_Mx(Mx, seg_s2, idx);
					res_temp_s2 = Nx * Mx; 
		
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<2, 1>(idx, i) = res_temp_s2 * (k. template block<2, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<2, 1>(idx, i) = res_temp_s2 * (k_x. template block<2, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 2>(i, idx) = (p_left_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
						p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
					}
				}
				if(StateDof > dof_measurement)
				{
					p_ = p_left_ - k*h_x*p_;
				}
				else
				{
					p_ = p_left_ - k_x * p_;
				}
				return;
			}
		}
	}
	//iterated error state EKF update for measurement as an Eigen matrix whose dimension is changing.
	//calculate measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function.
	void updateIteratedDynShare() {
		
		int t = 0;
		DynShareDataStruct<scalar_type> dyn_share;
		dyn_share.valid_ = true;
		dyn_share.converge_ = true;
		state x_propagated = x_;
		cov p_propagated = p_;
		int dof_measurement;
		int dof_measurement_noise;
		for(int i=-1; i<maximum_iter_; i++)
		{
			dyn_share.valid_ = true;
			h_dyn_share_ (x_,  dyn_share);
			//Matrix<scalar_type, Eigen::Dynamic, 1> h = h_dyn_share_ (x_,  dyn_share);
			Matrix<scalar_type, Eigen::Dynamic, 1> z = dyn_share.z_;
			Matrix<scalar_type, Eigen::Dynamic, 1> h = dyn_share.h_;
		#ifdef USE_sparse
			spMt h_x = dyn_share.h_x_.sparseView();
			spMt h_v = dyn_share.h_v_.sparseView();
			spMt r_view = dyn_share.r_.sparseView();
		#else
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r = dyn_share.r_; 
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x = dyn_share.h_x_;
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_v = dyn_share.h_v_;
		#endif	
			dof_measurement = h_x.rows();
			dof_measurement_noise = dyn_share.r_.rows();
			vectorized_state dx, dx_new;
			x_.boxminus(dx, x_propagated);
			dx_new = dx;
			if(! (dyn_share.valid_))
			{
				continue;
			}

			p_ = p_propagated;
			Matrix<scalar_type, 3, 3> res_temp_so3;
			mtk::vect<3, scalar_type> seg_so3;
			for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 3; i++){
					seg_so3(i) = dx(idx+i);
				}

				res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
				dx_new.template block<3, 1>(idx, 0) = res_temp_so3 * dx_new.template block<3, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 3>(i, idx) =(p_. template block<1, 3>(i, idx)) *  res_temp_so3.transpose();	
				}
			}
		
			Matrix<scalar_type, 2, 2> res_temp_s2;
			mtk::vect<2, scalar_type> seg_s2;
			for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 2; i++){
					seg_s2(i) = dx(idx + i);
				}

				Eigen::Matrix<scalar_type, 2, 3> Nx;
				Eigen::Matrix<scalar_type, 3, 2> Mx;
				x_.S2_Nx_yy(Nx, idx);
				x_propagated.S2_Mx(Mx, seg_s2, idx);
				res_temp_s2 = Nx * Mx; 
				dx_new.template block<2, 1>(idx, 0) = res_temp_s2 * dx_new.template block<2, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
				}
			}

			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k;
			if(StateDof > dof_measurement)
			{
			#ifdef USE_sparse
				Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k_temp = h_x * p_ * h_x.transpose();
				spMt r_temp = h_v * r_view * h_v.transpose();
				k_temp += r_temp;
				k = p_ * h_x.transpose() * k_temp.inverse();
			#else
				k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose() + h_v * r * h_v.transpose()).inverse();
			#endif
			}
			else
			{
			#ifdef USE_sparse
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Identity(dof_measurement_noise, dof_measurement_noise);
				Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>, Eigen::COLAMDOrdering<int>> solver; 
				solver.compute(r_view);
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in_temp = solver.solve(b);
				spMt r_in = r_in_temp.sparseView();
				spMt k_temp = h_x.transpose() * r_in * h_x;
				cov p_temp = p_.inverse();
				p_temp += k_temp;
				k = p_temp.inverse() * h_x.transpose() * r_in;
			#else
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in = (h_v*r*h_v.transpose()).inverse();
				k = (h_x.transpose() * r_in * h_x + p_.inverse()).inverse() * h_x.transpose() * r_in;
			#endif 
			}

			cov k_x = k * h_x;
			Matrix<scalar_type, StateDof, 1> dx_step = k * (z - h) + (k_x - Matrix<scalar_type, StateDof, StateDof>::Identity()) * dx_new; 
			state x_before = x_;
			x_.boxplus(dx_step);
			dyn_share.converge_ = true;
			for(int i = 0; i < StateDof ; i++)
			{
				if(std::fabs(dx_step[i]) > limit_[i])
				{
					dyn_share.converge_ = false;
					break;
				}
			}
			if(dyn_share.converge_) t++;
			if(t > 1 || i == maximum_iter_ - 1)
			{
				p_left_ = p_;
				std::cout << "iteration time:" << t << "," << i << std::endl;
		
				Matrix<scalar_type, 3, 3> res_temp_so3;
				mtk::vect<3, scalar_type> seg_so3;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
					int idx = (*it).first;
					for(int i = 0; i < 3; i++){
						seg_so3(i) = dx_step(i + idx);
					}
					res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
					for(int i = 0; i < int(StateDof); i++){
						p_left_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<3, 1>(idx, i) = res_temp_so3 * (k. template block<3, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<3, 1>(idx, i) = res_temp_so3 * (k_x. template block<3, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 3>(i, idx) = (p_left_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
						p_. template block<1, 3>(i, idx) = (p_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
					}
				}

				Matrix<scalar_type, 2, 2> res_temp_s2;
				mtk::vect<2, scalar_type> seg_s2;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
					int idx = (*it).first;
			
					for(int i = 0; i < 2; i++){
						seg_s2(i) = dx_step(i + idx);
					}
			
					Eigen::Matrix<scalar_type, 2, 3> Nx;
					Eigen::Matrix<scalar_type, 3, 2> Mx;
					x_.S2_Nx_yy(Nx, idx);
					x_propagated.S2_Mx(Mx, seg_s2, idx);
					res_temp_s2 = Nx * Mx; 
		
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<2, 1>(idx, i) = res_temp_s2 * (k. template block<2, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<2, 1>(idx, i) = res_temp_s2 * (k_x. template block<2, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 2>(i, idx) = (p_left_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
						p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
					}
				}
				if(StateDof > dof_measurement)
				{
					p_ = p_left_ - k*h_x*p_;
				}
				else
				{
					p_ = p_left_ - k_x * p_;
				}
				return;
			}
		}
	}

	//iterated error state EKF update for measurement as a dynamic manifold, whose dimension or type is changing.
	//the measurement and the measurement model are received in a dynamic manner.
	template<typename measurement_runtime, typename measurementModel_runtime>
	void updateIteratedDynRuntime(measurement_runtime z, measurementnoisecovariance_dyn R, measurementModel_runtime h_runtime) {
	
		int t = 0;
		bool valid = true;
		bool converg = true;
		state x_propagated = x_;
		cov p_propagated = p_;
		int dof_measurement;
		int dof_measurement_noise;
		for(int i=-1; i<maximum_iter_; i++)
		{
			valid = true;
		#ifdef USE_sparse
			spMt h_x = h_x_dyn_(x_, valid).sparseView();
			spMt h_v = h_v_dyn_(x_, valid).sparseView();
			spMt r_view = R.sparseView();
		#else
			Matrix<scalar_type, Eigen::Dynamic, StateDof> h_x = h_x_dyn_(x_, valid);
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_v = h_v_dyn_(x_, valid);
		#endif	
			measurement_runtime h_pred = h_runtime(x_, valid);
			dof_measurement = measurement_runtime::DOF;
			dof_measurement_noise = R.rows();
			vectorized_state dx, dx_new;
			x_.boxminus(dx, x_propagated);
			dx_new = dx;
			if(! valid)
			{
				continue; 
			}

			p_ = p_propagated;
			Matrix<scalar_type, 3, 3> res_temp_so3;
			mtk::vect<3, scalar_type> seg_so3;
			for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 3; i++){
					seg_so3(i) = dx(idx+i);
				}

				res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
				dx_new.template block<3, 1>(idx, 0) = res_temp_so3 * dx_new.template block<3, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 3>(i, idx) =(p_. template block<1, 3>(i, idx)) *  res_temp_so3.transpose();	
				}
			}
		
			Matrix<scalar_type, 2, 2> res_temp_s2;
			mtk::vect<2, scalar_type> seg_s2;
			for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 2; i++){
					seg_s2(i) = dx(idx + i);
				}

				Eigen::Matrix<scalar_type, 2, 3> Nx;
				Eigen::Matrix<scalar_type, 3, 2> Mx;
				x_.S2_Nx_yy(Nx, idx);
				x_propagated.S2_Mx(Mx, seg_s2, idx);
				res_temp_s2 = Nx * Mx; 
				dx_new.template block<2, 1>(idx, 0) = res_temp_s2 * dx_new.template block<2, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
				}
			}

			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k;
			if(StateDof > dof_measurement)
			{
			#ifdef USE_sparse
				Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k_temp = h_x * p_ * h_x.transpose();
				spMt r_temp = h_v * r_view * h_v.transpose();
				k_temp += r_temp;
				k = p_ * h_x.transpose() * k_temp.inverse();
			#else
				k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose() + h_v * R * h_v.transpose()).inverse();
			#endif
			}
			else
			{
			#ifdef USE_sparse
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Identity(dof_measurement_noise, dof_measurement_noise);
				Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>, Eigen::COLAMDOrdering<int>> solver; 
				solver.compute(r_view);
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in_temp = solver.solve(b);
				spMt r_in = r_in_temp.sparseView();
				spMt k_temp = h_x.transpose() * r_in * h_x;
				cov p_temp = p_.inverse();
				p_temp += k_temp;
				k = p_temp.inverse() * h_x.transpose() * r_in;
			#else
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in = (h_v*R*h_v.transpose()).inverse();
				k = (h_x.transpose() * r_in * h_x + p_.inverse()).inverse() * h_x.transpose() * r_in;
			#endif 
			}
			cov k_x = k * h_x;
			Eigen::Matrix<scalar_type, measurement_runtime::DOF, 1> innovation;
			z.boxminus(innovation, h_pred);
			Matrix<scalar_type, StateDof, 1> dx_step = k * innovation + (k_x - Matrix<scalar_type, StateDof, StateDof>::Identity()) * dx_new; 
			state x_before = x_;
			x_.boxplus(dx_step);
			converg = true;
			for(int i = 0; i < StateDof ; i++)
			{
				if(std::fabs(dx_step[i]) > limit_[i])
				{
					converg = false;
					break;
				}
			}
			if(converg) t++;
			if(t > 1 || i == maximum_iter_ - 1)
			{
				p_left_ = p_;
				std::cout << "iteration time:" << t << "," << i << std::endl;
		
				Matrix<scalar_type, 3, 3> res_temp_so3;
				mtk::vect<3, scalar_type> seg_so3;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
					int idx = (*it).first;
					for(int i = 0; i < 3; i++){
						seg_so3(i) = dx_step(i + idx);
					}
					res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<3, 1>(idx, i) = res_temp_so3 * (k. template block<3, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<3, 1>(idx, i) = res_temp_so3 * (k_x. template block<3, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 3>(i, idx) = (p_left_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
						p_. template block<1, 3>(i, idx) = (p_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
					}
				}

				Matrix<scalar_type, 2, 2> res_temp_s2;
				mtk::vect<2, scalar_type> seg_s2;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
					int idx = (*it).first;
			
					for(int i = 0; i < 2; i++){
						seg_s2(i) = dx_step(i + idx);
					}
			
					Eigen::Matrix<scalar_type, 2, 3> Nx;
					Eigen::Matrix<scalar_type, 3, 2> Mx;
					x_.S2_Nx_yy(Nx, idx);
					x_propagated.S2_Mx(Mx, seg_s2, idx);
					res_temp_s2 = Nx * Mx; 
		
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<2, 1>(idx, i) = res_temp_s2 * (k. template block<2, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<2, 1>(idx, i) = res_temp_s2 * (k_x. template block<2, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 2>(i, idx) = (p_left_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
						p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
					}
				}
				if(StateDof > dof_measurement)
				{
					p_ = p_left_ - k*h_x*p_;
				}
				else
				{
					p_ = p_left_ - k_x * p_;
				}
				return;
			}
		}
	}

	//iterated error state EKF update for measurement as a dynamic manifold, whose dimension or type is changing.
	//the measurement and the measurement model are received in a dynamic manner.
	//calculate measurement (z), estimate measurement (h), partial differention matrices (h_x, h_v) and the noise covariance (R) at the same time, by only one function.
	template<typename measurement_runtime, typename measurementModel_dyn_runtime_share>
	void updateIteratedDynRuntimeShare(measurement_runtime z, measurementModel_dyn_runtime_share h) {
		
		int t = 0;
		DynRuntimeShareDataStruct<scalar_type> dyn_share;
		dyn_share.valid_ = true;
		dyn_share.converge_ = true;
		state x_propagated = x_;
		cov p_propagated = p_;
		int dof_measurement;
		int dof_measurement_noise;
		for(int i=-1; i<maximum_iter_; i++)
		{
			dyn_share.valid_ = true;
			measurement_runtime h_pred = h(x_,  dyn_share); 
			//measurement_runtime z = dyn_share.z_;
		#ifdef USE_sparse
			spMt h_x = dyn_share.h_x_.sparseView();
			spMt h_v = dyn_share.h_v_.sparseView();
			spMt r_view = dyn_share.r_.sparseView();
		#else
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r = dyn_share.r_; 
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x = dyn_share.h_x_;
			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_v = dyn_share.h_v_;
		#endif	
			dof_measurement = measurement_runtime::DOF;
			dof_measurement_noise = dyn_share.r_.rows();
			vectorized_state dx, dx_new;
			x_.boxminus(dx, x_propagated);
			dx_new = dx;
			if(! (dyn_share.valid_))
			{
				continue;
			}

			p_ = p_propagated;
			Matrix<scalar_type, 3, 3> res_temp_so3;
			mtk::vect<3, scalar_type> seg_so3;
			for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 3; i++){
					seg_so3(i) = dx(idx+i);
				}

				res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
				dx_new.template block<3, 1>(idx, 0) = res_temp_so3 * dx_new.template block<3, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 3>(i, idx) =(p_. template block<1, 3>(i, idx)) *  res_temp_so3.transpose();	
				}
			}
		
			Matrix<scalar_type, 2, 2> res_temp_s2;
			mtk::vect<2, scalar_type> seg_s2;
			for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 2; i++){
					seg_s2(i) = dx(idx + i);
				}

				Eigen::Matrix<scalar_type, 2, 3> Nx;
				Eigen::Matrix<scalar_type, 3, 2> Mx;
				x_.S2_Nx_yy(Nx, idx);
				x_propagated.S2_Mx(Mx, seg_s2, idx);
				res_temp_s2 = Nx * Mx; 
				dx_new.template block<2, 1>(idx, 0) = res_temp_s2 * dx_new.template block<2, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
				}
			}

			Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k;
			if(StateDof > dof_measurement)
			{
			#ifdef USE_sparse
				Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k_temp = h_x * p_ * h_x.transpose();
				spMt r_temp = h_v * r_view * h_v.transpose();
				k_temp += r_temp;
				k = p_ * h_x.transpose() * k_temp.inverse();
			#else
				k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose() + h_v * r * h_v.transpose()).inverse();
			#endif
			}
			else
			{
			#ifdef USE_sparse
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Identity(dof_measurement_noise, dof_measurement_noise);
				Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>, Eigen::COLAMDOrdering<int>> solver; 
				solver.compute(r_view);
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in_temp = solver.solve(b);
				spMt r_in =r_in_temp.sparseView();
				spMt k_temp = h_x.transpose() * r_in * h_x;
				cov p_temp = p_.inverse();
				p_temp += k_temp;
				k = p_temp.inverse() * h_x.transpose() * r_in;
			#else
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in = (h_v*r*h_v.transpose()).inverse();
				k = (h_x.transpose() * r_in * h_x + p_.inverse()).inverse() * h_x.transpose() * r_in;
			#endif 
			}
			cov k_x = k * h_x;
			Eigen::Matrix<scalar_type, measurement_runtime::DOF, 1> innovation;
			z.boxminus(innovation, h_pred);
			Matrix<scalar_type, StateDof, 1> dx_step = k * innovation + (k_x - Matrix<scalar_type, StateDof, StateDof>::Identity()) * dx_new; 
			state x_before = x_;
			x_.boxplus(dx_step);
			dyn_share.converge_ = true;
			for(int i = 0; i < StateDof ; i++)
			{
				if(std::fabs(dx_step[i]) > limit_[i])
				{
					dyn_share.converge_ = false;
					break;
				}
			}
			if(dyn_share.converge_) t++;
			if(t > 1 || i == maximum_iter_ - 1)
			{
				p_left_ = p_;
				std::cout << "iteration time:" << t << "," << i << std::endl;
		
				Matrix<scalar_type, 3, 3> res_temp_so3;
				mtk::vect<3, scalar_type> seg_so3;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
					int idx = (*it).first;
					for(int i = 0; i < 3; i++){
						seg_so3(i) = dx_step(i + idx);
					}
					res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
					for(int i = 0; i < int(StateDof); i++){
						p_left_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<3, 1>(idx, i) = res_temp_so3 * (k. template block<3, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<3, 1>(idx, i) = res_temp_so3 * (k_x. template block<3, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 3>(i, idx) = (p_left_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
						p_. template block<1, 3>(i, idx) = (p_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
					}
				}

				Matrix<scalar_type, 2, 2> res_temp_s2;
				mtk::vect<2, scalar_type> seg_s2;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
					int idx = (*it).first;
			
					for(int i = 0; i < 2; i++){
						seg_s2(i) = dx_step(i + idx);
					}
			
					Eigen::Matrix<scalar_type, 2, 3> Nx;
					Eigen::Matrix<scalar_type, 3, 2> Mx;
					x_.S2_Nx_yy(Nx, idx);
					x_propagated.S2_Mx(Mx, seg_s2, idx);
					res_temp_s2 = Nx * Mx; 
		
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i)); 
					}
					if(StateDof > dof_measurement)
					{
						for(int i = 0; i < dof_measurement; i++){
							k. template block<2, 1>(idx, i) = res_temp_s2 * (k. template block<2, 1>(idx, i));
						}
					}
					else
					{
						for(int i = 0; i < StateDof; i++){
							k_x. template block<2, 1>(idx, i) = res_temp_s2 * (k_x. template block<2, 1>(idx, i));
						}
					}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 2>(i, idx) = (p_left_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
						p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
					}
				}
				if(StateDof > dof_measurement)
				{
					p_ = p_left_ - k*h_x * p_;
				}
				else
				{
					p_ = p_left_ - k_x * p_;
				}
				return;
			}
		}
	}
	
	//iterated error state EKF update modified for one specific system.
	void updateIteratedDynShareModified(double R, double &solve_time) {
		
		DynShareDataStruct<scalar_type> dyn_share;
		dyn_share.valid_ = true;
		dyn_share.converge_ = true;
		int t = 0;
		state x_propagated = x_;
		cov p_propagated = p_;
		int dof_measurement; 
		
		Matrix<scalar_type, StateDof, 1> k_h;
		Matrix<scalar_type, StateDof, StateDof> k_x; 
		
		vectorized_state dx_new = vectorized_state::Zero();
		for(int i=-1; i<maximum_iter_; i++)
		{
			dyn_share.valid_ = true;	
			h_dyn_share_(x_, dyn_share);

			if(! dyn_share.valid_)
			{
				continue; 
			}

			//Matrix<scalar_type, Eigen::Dynamic, 1> h = h_dyn_share_(x_, dyn_share);
			#ifdef USE_sparse
				spMt h_x = dyn_share.h_x_.sparseView();
			#else
				Eigen::Matrix<scalar_type, Eigen::Dynamic, 12> h_x = dyn_share.h_x_;
			#endif
			double solve_start = omp_get_wtime();
			dof_measurement = h_x.rows();
			vectorized_state dx;
			x_.boxminus(dx, x_propagated);
			dx_new = dx;
			
			
			
			p_ = p_propagated;
			
			Matrix<scalar_type, 3, 3> res_temp_so3;
			mtk::vect<3, scalar_type> seg_so3;
			for (std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 3; i++){
					seg_so3(i) = dx(idx+i);
				}

				res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
				dx_new.template block<3, 1>(idx, 0) = res_temp_so3 * dx_new.template block<3, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 3>(i, idx) =(p_. template block<1, 3>(i, idx)) *  res_temp_so3.transpose();	
				}
			}

			Matrix<scalar_type, 2, 2> res_temp_s2;
			mtk::vect<2, scalar_type> seg_s2;
			for (std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
				int idx = (*it).first;
				int dim = (*it).second;
				for(int i = 0; i < 2; i++){
					seg_s2(i) = dx(idx + i);
				}

				Eigen::Matrix<scalar_type, 2, 3> Nx;
				Eigen::Matrix<scalar_type, 3, 2> Mx;
				x_.S2_Nx_yy(Nx, idx);
				x_propagated.S2_Mx(Mx, seg_s2, idx);
				res_temp_s2 = Nx * Mx; 
				dx_new.template block<2, 1>(idx, 0) = res_temp_s2 * dx_new.template block<2, 1>(idx, 0);
				for(int i = 0; i < StateDof; i++){
					p_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i));	
				}
				for(int i = 0; i < StateDof; i++){
					p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
				}
			}
			//Matrix<scalar_type, StateDof, Eigen::Dynamic> k;
			//Matrix<scalar_type, StateDof, 1> k_h;
			//Matrix<scalar_type, StateDof, StateDof> k_x; 

			/*
			if(StateDof > dof_measurement)
			{
				k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose()/R + Eigen::Matrix<double, Dynamic, Dynamic>::Identity(dof_measurement, dof_measurement)).inverse()/R;
			}
			else
			{
				k= (h_x.transpose() * h_x + (p_/R).inverse()).inverse()*h_x.transpose();
			}
			*/

			if(StateDof > dof_measurement)
			{
			//#ifdef USE_sparse
				//Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k_temp = h_x * p_ * h_x.transpose();
				//spMt r_temp = h_v * r_view * h_v.transpose();
				//k_temp += r_temp;
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x_cur = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Zero(dof_measurement, StateDof);
				h_x_cur.topLeftCorner(dof_measurement, 12) = h_x;
				/*
				h_x_cur.col(0) = h_x.col(0);
				h_x_cur.col(1) = h_x.col(1);
				h_x_cur.col(2) = h_x.col(2);
				h_x_cur.col(3) = h_x.col(3);
				h_x_cur.col(4) = h_x.col(4);
				h_x_cur.col(5) = h_x.col(5);
				h_x_cur.col(6) = h_x.col(6);
				h_x_cur.col(7) = h_x.col(7);
				h_x_cur.col(8) = h_x.col(8);
				h_x_cur.col(9) = h_x.col(9);
				h_x_cur.col(10) = h_x.col(10);
				h_x_cur.col(11) = h_x.col(11);
				*/
				
				Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> k = p_ * h_x_cur.transpose() * (h_x_cur * p_ * h_x_cur.transpose()/R + Eigen::Matrix<double, Dynamic, Dynamic>::Identity(dof_measurement, dof_measurement)).inverse()/R;
				k_h = k * dyn_share.h_;
				k_x = k * h_x_cur;
			//#else
			//	k= p_ * h_x.transpose() * (h_x * p_ * h_x.transpose() + h_v * R * h_v.transpose()).inverse();
			//#endif
			}
			else
			{
			#ifdef USE_sparse
				//Eigen::Matrix<scalar_type, StateDof, StateDof> b = Eigen::Matrix<scalar_type, StateDof, StateDof>::Identity();
				//Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>, Eigen::COLAMDOrdering<int>> solver; 
				spMt hth = h_x.transpose() * h_x;
				cov p_temp = (p_/R).inverse();
				p_temp. template block<12, 12>(0, 0) += hth;
				p_temp = p_temp.inverse();
				/*
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x_cur = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Zero(dof_measurement, StateDof);
				h_x_cur.col(0) = h_x.col(0);
				h_x_cur.col(1) = h_x.col(1);
				h_x_cur.col(2) = h_x.col(2);
				h_x_cur.col(3) = h_x.col(3);
				h_x_cur.col(4) = h_x.col(4);
				h_x_cur.col(5) = h_x.col(5);
				h_x_cur.col(6) = h_x.col(6);
				h_x_cur.col(7) = h_x.col(7);
				h_x_cur.col(8) = h_x.col(8);
				h_x_cur.col(9) = h_x.col(9);
				h_x_cur.col(10) = h_x.col(10);
				h_x_cur.col(11) = h_x.col(11);
				*/
				k = p_temp. template block<StateDof, 12>(0, 0) * h_x.transpose();
				k_x = cov::Zero();
				k_x. template block<StateDof, 12>(0, 0) = p_inv. template block<StateDof, 12>(0, 0) * hth;
				/*
				solver.compute(r_view);
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> r_in_temp = solver.solve(b);
				spMt r_in =r_in_temp.sparseView();
				spMt k_temp = h_x.transpose() * r_in * h_x;
				cov p_temp = p_.inverse();
				p_temp += k_temp;
				k = p_temp.inverse() * h_x.transpose() * r_in;
				*/
			#else
				cov p_temp = (p_/R).inverse();
				//Eigen::Matrix<scalar_type, 12, Eigen::Dynamic> h_T = h_x.transpose();
				Eigen::Matrix<scalar_type, 12, 12> hth = h_x.transpose() * h_x; 
				p_temp. template block<12, 12>(0, 0) += hth;
				/*
				Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x_cur = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Zero(dof_measurement, StateDof);
				//std::cout << "line 1767" << std::endl;
				h_x_cur.col(0) = h_x.col(0);
				h_x_cur.col(1) = h_x.col(1);
				h_x_cur.col(2) = h_x.col(2);
				h_x_cur.col(3) = h_x.col(3);
				h_x_cur.col(4) = h_x.col(4);
				h_x_cur.col(5) = h_x.col(5);
				h_x_cur.col(6) = h_x.col(6);
				h_x_cur.col(7) = h_x.col(7);
				h_x_cur.col(8) = h_x.col(8);
				h_x_cur.col(9) = h_x.col(9);
				h_x_cur.col(10) = h_x.col(10);
				h_x_cur.col(11) = h_x.col(11);
				*/
				cov p_inv = p_temp.inverse();
				//std::cout << "line 1781" << std::endl;
				k_h = p_inv. template block<StateDof, 12>(0, 0) * h_x.transpose() * dyn_share.h_;
				//std::cout << "line 1780" << std::endl;
				//cov HTH_cur = cov::Zero();
				//HTH_cur. template block<12, 12>(0, 0) = hth;
				k_x.setZero(); // = cov::Zero();
				k_x. template block<StateDof, 12>(0, 0) = p_inv. template block<StateDof, 12>(0, 0) * hth;
				//k= (h_x.transpose() * h_x + (p_/R).inverse()).inverse()*h_x.transpose();
			#endif 
			}

			//k_x = k * h_x;
			Matrix<scalar_type, StateDof, 1> dx_step = k_h + (k_x - Matrix<scalar_type, StateDof, StateDof>::Identity()) * dx_new; 
			state x_before = x_;
			x_.boxplus(dx_step);
			dyn_share.converge_ = true;
			for(int i = 0; i < StateDof ; i++)
			{
				if(std::fabs(dx_step[i]) > limit_[i])
				{
					dyn_share.converge_ = false;
					break;
				}
			}
			if(dyn_share.converge_) t++;
			
			if(!t && i == maximum_iter_ - 2)
			{
				dyn_share.converge_ = true;
			}

			if(t > 1 || i == maximum_iter_ - 1)
			{
				p_left_ = p_;
				//std::cout << "iteration time" << t << "," << i << std::endl; 
				Matrix<scalar_type, 3, 3> res_temp_so3;
				mtk::vect<3, scalar_type> seg_so3;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.SO3_state.begin(); it != x_.SO3_state.end(); it++) {
					int idx = (*it).first;
					for(int i = 0; i < 3; i++){
						seg_so3(i) = dx_step(i + idx);
					}
					res_temp_so3 = mtk::A_matrix(seg_so3).transpose();
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<3, 1>(idx, i) = res_temp_so3 * (p_. template block<3, 1>(idx, i)); 
					}
					// if(StateDof > dof_measurement)
					// {
					// 	for(int i = 0; i < dof_measurement; i++){
					// 		k.template block<3, 1>(idx, i) = res_temp_so3 * (k. template block<3, 1>(idx, i));
					// 	}
					// }
					// else
					// {
						for(int i = 0; i < 12; i++){
							k_x. template block<3, 1>(idx, i) = res_temp_so3 * (k_x. template block<3, 1>(idx, i));
						}
					//}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 3>(i, idx) = (p_left_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
						p_. template block<1, 3>(i, idx) = (p_. template block<1, 3>(i, idx)) * res_temp_so3.transpose();
					}
				}

				Matrix<scalar_type, 2, 2> res_temp_s2;
				mtk::vect<2, scalar_type> seg_s2;
				for(typename std::vector<std::pair<int, int> >::iterator it = x_.S2_state.begin(); it != x_.S2_state.end(); it++) {
					int idx = (*it).first;

					for(int i = 0; i < 2; i++){
						seg_s2(i) = dx_step(i + idx);
					}

					Eigen::Matrix<scalar_type, 2, 3> Nx;
					Eigen::Matrix<scalar_type, 3, 2> Mx;
					x_.S2_Nx_yy(Nx, idx);
					x_propagated.S2_Mx(Mx, seg_s2, idx);
					res_temp_s2 = Nx * Mx; 
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<2, 1>(idx, i) = res_temp_s2 * (p_. template block<2, 1>(idx, i)); 
					}
					// if(StateDof > dof_measurement)
					// {
					// 	for(int i = 0; i < dof_measurement; i++){
					// 		k. template block<2, 1>(idx, i) = res_temp_s2 * (k. template block<2, 1>(idx, i));
					// 	}
					// }
					// else
					// {
						for(int i = 0; i < 12; i++){
							k_x. template block<2, 1>(idx, i) = res_temp_s2 * (k_x. template block<2, 1>(idx, i));
						}
					//}
					for(int i = 0; i < StateDof; i++){
						p_left_. template block<1, 2>(i, idx) = (p_left_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
						p_. template block<1, 2>(i, idx) = (p_. template block<1, 2>(i, idx)) * res_temp_s2.transpose();
					}
				}

				// if(StateDof > dof_measurement)
				// {
				// 	Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x_cur = Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Zero(dof_measurement, StateDof);
				// 	h_x_cur.topLeftCorner(dof_measurement, 12) = h_x;
				// 	/*
				// 	h_x_cur.col(0) = h_x.col(0);
				// 	h_x_cur.col(1) = h_x.col(1);
				// 	h_x_cur.col(2) = h_x.col(2);
				// 	h_x_cur.col(3) = h_x.col(3);
				// 	h_x_cur.col(4) = h_x.col(4);
				// 	h_x_cur.col(5) = h_x.col(5);
				// 	h_x_cur.col(6) = h_x.col(6);
				// 	h_x_cur.col(7) = h_x.col(7);
				// 	h_x_cur.col(8) = h_x.col(8);
				// 	h_x_cur.col(9) = h_x.col(9);
				// 	h_x_cur.col(10) = h_x.col(10);
				// 	h_x_cur.col(11) = h_x.col(11);
				// 	*/
				// 	p_ = p_left_ - k*h_x_cur * p_;
				// }
				// else
				//{
					p_ = p_left_ - k_x.template block<StateDof, 12>(0, 0) * p_.template block<12, StateDof>(0, 0);
				//}
				solve_time += omp_get_wtime() - solve_start;
				return;
			}
			solve_time += omp_get_wtime() - solve_start;
		}
	}

	void changeX(state &input_state)
	{
		x_ = input_state;
		if((!x_.vect_state.size())&&(!x_.SO3_state.size())&&(!x_.S2_state.size()))
		{
			x_.build_S2_state();
			x_.build_SO3_state();
			x_.build_vect_state();
		}
	}

	void changeP(cov &input_cov)
	{
		p_ = input_cov;
	}

	const state& getX() const {
		return x_;
	}
	const cov& getP() const {
		return p_;
	}
private:
	state x_;
	measurement m_;
	cov p_;
	spMt l_;
	spMt f_x_1_;
	spMt f_x_2_;
	cov f_x1_ = cov::Identity();
	cov f_x2_ = cov::Identity();
	cov p_left_ = cov::Identity();

	processModel *f_;
	processMatrix1 *f_x_;
	processMatrix2 *f_w_;

	measurementModel *h_;
	measurementMatrix1 *h_x_;
	measurementMatrix2 *h_v_;

	measurementModel_dyn *h_dyn_;
	measurementMatrix1_dyn *h_x_dyn_;
	measurementMatrix2_dyn *h_v_dyn_;

	measurementModel_share *h_share_;
	measurementModel_dyn_share *h_dyn_share_;

	int maximum_iter_ = 0;
	scalar_type limit_[StateDof];
	
	template <typename T>
    T checkSafeUpdate( T temp_vec_in )
    {
        T temp_vec = temp_vec_in;
        if ( std::isnan( temp_vec(0, 0) ) )
        {
            temp_vec.setZero();
            return temp_vec;
        }
        double angular_dis = temp_vec.block( 0, 0, 3, 1 ).norm() * 57.3;
        double pos_dis = temp_vec.block( 3, 0, 3, 1 ).norm();
        if ( angular_dis >= 20 || pos_dis > 1 )
        {
            printf( "Angular dis = %.2f, pos dis = %.2f\r\n", angular_dis, pos_dis );
            temp_vec.setZero();
        }
        return temp_vec;
    }
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace esekfom

#endif //  ESEKFOM_EKF_HPP
