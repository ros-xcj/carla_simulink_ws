DP_Planner::DP_Planner(){
    std::cout << "DP 规划" << std::endl;
}

Frenet_frame_trajectory DP_Planner::switch_trajectory(const std::vector<Frenet_frame_trajectory>& fre_traj_,const std::vector<Frenet_frame_point>&obs_traj, double target_s,double desired_v){
    Frenet_frame_trajectory switch_traj_;

    //J=w1​Jref​+w2​Jobs​+w3​Jcomfort​+w4​Jspeed

    for(auto& traj_ : fre_traj_){
        double J_ref = 0.0;
        double J_obs = 0.0;
        double J_comfort = 0.0;
        double J_speed = 0.0;
        double min_cost = std::numeric_limits<double>::max();
        if(end_s == 0 || traj_.l.empty()) continue;

        double end_s = traj_.s.back();
        double avg_l = std::accumulate(traj_.l.begin(),traj_.l.end(),0.0)/traj_.l.size();
        double end_v = traj_.s_dot.back();


        //参考轨迹代价(有没有到该到的地方，有没有贴着中心线走，有没有跑对相对速度)
        J_ref += w_ref * std::pow(end_s-target_s,2);
        J_ref += w_ref * std::pow(avg_l,2);
        J_ref += w_ref * std::pow(end_v-desired_v,2);

        //距离障碍物
        for(auto& obs : obs_traj){
            double dis_obs = distance_to_trajecotry(traj_,obs.s,obs.l);
            if(dis_obs < 1.0){
                J_obs = std::numeric_limits<double>::max();
            }else{
                J_obs = w_obs * 1.0/dis_obs;
            }
        }

        //舒适性
        double max_a = *std::max_element(traj_.s_ddot.begin(),traj_.s_ddot.end());
        J_comfort += w_comfort * std::pow(max_a,2);
        double sum_jerk = 0.0;
        for(int i = 1; i < traj_.s_ddot.size(); ++i){
            double jerk = (traj_.s_ddot[i]-traj_.s_ddot[i-1])/(traj_.t[i]-traj_.t[i-1]);
            sum_jerk += jerk*jerk;
        
        }
        double avg_jerk = sum_jerk/traj_.s_ddot.size();
        J_comfort += w_comfort*avg_jerk;

        //速度代价
        double vel_dev = *std::max_element(traj_.s_dot.begin(),traj_.s_dot.end())-desired_v;
        J_speed += w_speed * std::pow(vel_dev,2);

        double cost = J_ref + J_obs + J_comfort + J_speed;
        
        if(cost < min_cost){
            min_cost = cost;
            switch_traj_ = traj_;
        }



        

        




        

    } 



    return switch_traj_;

}


double distance_to_trajecotry(const Frenet_frame_trajectory& traj, const double s,const double l){
    double min_dist = std::numeric_limits<double>::max();
    double ds = traj.s - s;
    double dl = traj.l - l;
    min_dist = std::sqrt(ds*ds + dl*dl);
    return min_dist;
}