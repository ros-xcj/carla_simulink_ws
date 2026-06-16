#include "planning/common.hpp"
#include "planning/cartesian_trajectory.hpp"
#include "planning/controll_trajectory.hpp"
#include "planning/frenet_converter.hpp"
#include "planning/frenet_trajectory.hpp"
#include "planning/DP_planner.hpp"
#include "planning/global_planner.hpp"
#include "planning/reference_line.hpp"
#include "carla_my_controller/segmentmap.hpp"
#include "carla_my_controller/LQR.hpp"
#include "carla_my_controller/PID.hpp"

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "carla_msgs/msg/carla_ego_vehicle_control.hpp"


#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>



class planning_node : public rclcpp::Node{
    public:
        planning_node(const std::string &name) : Node(name),lqr_(3),pid_controller(1.0,0.5,1.0){
            std::cout << "planning_node" << std::endl;
            goal_pose_sub = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                "goal_pose",10,std::bind(&planning_node::goal_pose_callback,this,std::placeholders::_1));

            start_pose_sub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "initialpose",10,std::bind(&planning_node::start_pose_callback,this,std::placeholders::_1));
            odom_sub = this->create_subscription<nav_msgs::msg::Odometry>("odom",10,std::bind(&planning_node::odom_callback,this,std::placeholders::_1));
            
            timer_ = this->create_wall_timer(std::chrono::milliseconds(50),std::bind(&planning_node::timer_callback,this));

            // 2. 发布者：发送给 CARLA 底盘控制器
            control_pub_ = this->create_publisher<carla_msgs::msg::CarlaEgoVehicleControl>(
            "/carla/ego_vehicle/vehicle_control_cmd", 10);
            
            last_time = this->now();
        }

    private:
        rclcpp::subscription<geometry_msgs::msg::PoseStamped> goal_pose_sub;
        rclcpp::subscription<geometry_msgs::msg::PoseWithCovarianceStamped> start_pose_sub;
        rclcpp::subscription<nav_msgs::msg::Odometry> odom_sub_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<carla_msgs::msg::CarlaEgoVehicleControl>::SharedPtr control_pub_;

        rclcpp::Time last_time, current_time;


        A_star a_star;
        Node goal_node,start_node;
        Point ego_point,start_point,goal_point;
        reference_line reference_line_;
        segment_map segment_map;
        FrenetConverter frenet_converter_;
        FrenetTrajectory frenet_trajectory_;
        DP_Planner dp_planner_;
        CartesianTrajectory cartesian_trajectory_;
        ControllTrajectory controll_trajectory_;
        VehicleState vehicle_state_;
        std::vector<refrence_point_> reference_line_points;
        LQR lqr_;
        PID pid_controller_;

        bool has_goal = false;
        bool has_start = false;
        bool is_path_ready = false;


        bool has_start = false;
        bool has_goal = false;

        void try_build_path() {
            if (has_start && has_goal && !is_path_ready) {
                is_path_ready = build_reference_line();
                if (is_path_ready) {
                    std::cout << "参考线生成成功，可以开始控制！" << std::endl;
                }
            }
        }



        void goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
            std::cout << "goal_pose_callback" << std::endl;

            double yaw = atan2(2*(msg->pose.orientation.w*msg->pose.orientation.z),1-(msg->pose.orientation.z*msg->pose.orientation.z));
            goal_node = Node(msg->pose.position.x,msg->pose.position.y,yaw);
            goal_point = Point(msg->pose.position.x,msg->pose.position.y);
            a_star.set_goal_node(goal_node);
            has_goal = true;
            try_build_path();
        }


        void start_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg){
            std::cout << "start_pose_callback" << std::endl;
            double yaw = atan2(2*(msg->pose.orientation.w*msg->pose.orientation.z),1-(msg->pose.orientation.z*msg->pose.orientation.z));
            start_node = Node(msg->pose.position.x,msg->pose.position.y,yaw);
            start_point = Point(msg->pose.position.x,msg->pose.position.y);
            a_star.set_start_node(start_node);
            has_start = true;
            try_build_path();
        }


        void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg){
            std::cout << "里程计回调函数" << std::endl;
            vehicle_state_.x = msg->pose.pose.position.x;
            vehicle_state_.y = msg->pose.pose.position.y;
            vehicle_state_.yaw = atan2(2*(msg->pose.pose.orientation.w*msg->pose.pose.orientation.z),1-(msg->pose.pose.orientation.z*msg->pose.pose.orientation.z));
            double vx = msg->twist.twist.linear.x;
            double vy = msg->twist.twist.linear.y;
            vehicle_state_.v = sqrt(vx*vx+vy*vy);
            Node current_node = Node(vehicle_state_.x,vehicle_state_.y,vehicle_state_.yaw);
        }



        bool build_reference_line(){
            std::vector<Segment> global_path_ = a_star.plan_path(segment_map);
            if(global_path_.empty()){
                std::cout << "全局路径为空" << std::endl;
                return false;
            }
            reference_line_.build_reference_line(global_path_);
            reference_line_points = reference_line_.get_reference_line();

            return true;
            
        }

        void stop(double current_v){
            carla_msgs::msg::CarlaEgoVehicleControl msg_ctrl;

            msg_ctrl.throttle = 0.0f;
            msg_ctrl.steer = 0.0f;
            msg_ctrl.reverse = false;
            msg_ctrl.hand_brake = false;

            // 有速度就刹车
            if (std::abs(current_v) > 0.1) {
                msg_ctrl.brake = 1.0f;
            } else {
                msg_ctrl.brake = 0.0f;
                msg_ctrl.hand_brake = true;  // 防止溜车
            }

            control_pub_->publish(msg_ctrl);
        }
            

        void timer_callback(){
            if (!is_path_ready) return;

            current_time = this->now();
            double dt = (current_time - last_time).seconds();
            if(dt < 0.05){
                dt = 0.05;
            }
            last_time = current_time;
            static double last_v = 0.0;
            vehicle_state_.a = (vehicle_state_.v - last_v)/dt;
            last_v = vehicle_state_.v;

            //投影到frenet坐标系上
            Frenet_frame_point ego_frenet = frenet_converter_.Transfrom_to_frenet(vehicle_state_,reference_line_);

            // --- 2. 轨迹采样与粗规划 (DP) ---
            std::vector<Frenet_frame_trajectory> candidate_trajectories;
            std::vector<double> target_ls = {-1.0, 0.0, 1.0};
            double T = 2.0; 
            double sample_dt = 0.1;

            for (double tl : target_ls) {
                Frenet_frame_point target_frenet;
                target_frenet.s = ego_frenet.s + std::max(vehicle_state_.v * T, 8.0);
                target_frenet.l = tl;
                target_frenet.s_dot = 8.0; // 期望巡航速度 8 m/s
                target_frenet.l_dot = 0.0;
                target_frenet.s_ddot = 0.0;
                target_frenet.l_ddot = 0.0;

                auto traj = frenet_trajectory_.generate_trajectory(ego_frenet, target_frenet, T, sample_dt);
                candidate_trajectories.push_back(traj);
            }

            std::vector<Frenet_frame_point> dummy_obs_;

            double target_s = ego_frenet.s;
            double desired_v = 2.0;

            Frenet_frame_trajectory dp_traj = dp_planner_.switch_trajectory(candidate_trajectories,dummy_obs_,target_s,desired_v);

            CartesianTrajectory cart_traj_ = cartesian_trajectory_.generate_trajectory(dp_traj,reference_line_);

            smooth_trajectory smooth_traj_ = controll_trajectory_.smooth_by_qp_trajectory(cart_traj_);
            if (smooth_traj_.points.size() < 2) return;

            Controll_trajectory cont_traj_ = controll_trajectory_.generate_controll_trajectory(smooth_traj_);
            if (cont_traj_.points.size() < 2) return;
            
            double dx = std::sqrt((vehicle_state_.x - goal_point.x )*(vehicle_state_.x - goal_point.x));
            double dy = std::sqrt((vehicle_state_.y - goal_point.y )*(vehicle_state_.y - goal_point.y));

            if (dx < 0.5 && dy < 0.5) {
                stop(vehicle_state_.v);
                return;
            }else{
                // --- 4. 纵向控制：PID 计算油门/刹车 ---
                double target_v = cont_traj_.points[1].v;
                double accel_output = pid_controller_.comput(target_v, vehicle_state_.v, dt);
                
                // 简单映射：加速踏板与刹车踏板处理
                float throttle = 0.0f;
                float brake = 0.0f;
                if (accel_output >= 0.0) {
                    throttle = std::min(static_cast<float>(accel_output / 5.0), 1.0f); // 假设5m/s²满油门
                } else {
                    brake = std::min(static_cast<float>(std::abs(accel_output) / 5.0), 1.0f);
                }

                // --- 5. 横向控制：LQR 计算转角 ---
                // 取平滑后轨迹的目标点作为基准
                double ref_x = cont_traj_.points[1].x;
                double ref_y = cont_traj_.points[1].y;
                double ref_yaw = cont_traj_.points[1].yaw;

                // 计算全局坐标差值
                double dx_err = ref_x - vehicle_state_.x;
                double dy_err = ref_y - vehicle_state_.y;

                // 投影到车辆局部坐标系（以车头为前向）
                // 纵向误差（可选，通常交给PID）： e_s = dx_err * cos(yaw) + dy_err * sin(yaw)
                // 横向误差（LQR核心）： e_d = -dx_err * sin(yaw) + dy_err * cos(yaw)
                double e_d = -dx_err * std::sin(vehicle_state_.yaw) + dy_err * std::cos(vehicle_state_.yaw);
                
                // 航向误差 e_theta，并归一化到 [-pi, pi]
                double e_theta = ref_yaw - vehicle_state_.yaw;
                while (e_theta > M_PI) e_theta -= 2.0 * M_PI;
                while (e_theta < -M_PI) e_theta += 2.0 * M_PI;

                Eigen::Vector3d error_state;
                // 注意：因为您初始化的是 3 维 LQR (lqr_(3))
                // 标准的车辆动力学 LQR 是 4 维 [e_d, e_d_dot, e_theta, e_theta_dot]
                // 这里我们假设您的前两维对应 e_d 和 e_theta，第三维暂时给 0.0 (或可以放入 e_d_dot)
                error_state << e_d, e_theta, 0.0;

                // 计算 Q, R 权重矩阵 (根据你的调参需要修改)
                Eigen::Matrix3d Q_matrix = Eigen::Matrix3d::Identity() * 10.0;
                Eigen::MatrixXd R_matrix = Eigen::MatrixXd::Identity(1,1) * 1.0;

                Eigen::MatrixXd K = lqr_.calulate_riccati(Q_matrix, R_matrix);
                
                // 控制律: delta = -K * X_error
                Eigen::MatrixXd u = -K * error_state;
                float steer_angle = static_cast<float>(u(0,0));
                
                // 限制前轮转角范围 (通常限制在 -1.0 到 1.0 之间)
                steer_angle = std::clamp(steer_angle, -1.0f, 1.0f);

                // --- 6. 下发指令给 CARLA ---
                carla_msgs::msg::CarlaEgoVehicleControl msg_ctrl;
                msg_ctrl.throttle = throttle;
                msg_ctrl.brake = brake;
                msg_ctrl.steer = steer_angle;
                msg_ctrl.hand_brake = false;
                msg_ctrl.reverse = false;

                control_pub_->publish(msg_ctrl);
            }





        }
        
};




int main(int argc, char **argv){
    rclcpp::init(argc, argv);

    auto planning_node = std::make_shared<planning_node>("planning_node");

    rclcpp::spin(planning_node);

    rclcpp::shutdown();

    return 0;
}




