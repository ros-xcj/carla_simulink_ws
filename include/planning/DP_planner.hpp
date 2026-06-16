#include "planning/common.hpp"
#include <iostream>
#include <vector>



class DP_Planner{
    public:
        DP_Planner();

        Frenet_frame_trajectory switch_trajectory(const Frenet_frame_trajectory& fre_traj_);



    private:
        double w_ref = 1.0;
        double w_obs = 1.0;
        double w_speed = 1.0;
        double w_comfort = 1.0;


};