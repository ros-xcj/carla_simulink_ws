#include "planning/cartesian_trajectory.hpp"
#include "planning/common.hpp"
#include <osqp.hpp>
#include <Eigen/Dense>
#include <iostream>

class ControllTrajectory{
    public: 
        ControllTrajectory();
        smooth_trajectory smooth_by_qp_trajectory(const cartesian_trajectory& cart_traj);

        Controll_trajectory generate_trajectory(const Frenet_frame_trajectory& fre_traj,const Reference_line& ref_line);
        bool line_solver(const Eigen::SparseMatrix<double> &P, Eigen::MatrixXd &Q, const Eigen::SparseMatrix<double> &A, Eigen::MatrixXd &lowerBound, Eigen::MatrixXd &upperBound, Eigen::VectorXd &QPSolution, const int &n);



    private:
        double weight_smoothness_ = 1000.0; // 平滑权重
        double weight_jerk_ = 100.0; // 加加速度权重
        double weight_reference_ = 1.0; // 参考轨迹权重

        // 补充纵向平滑和运动学计算缺失的变量
        double weight_velocity_ = 1.0;
        double weight_acceleration_ = 10.0;
        double wheelbase_ = 2.8; // 根据实际阿克曼车辆轴距修改

}
