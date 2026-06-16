#include "planning/frenet_trajectory.hpp"
#include <iostream>
#include <Eigen/Dense>
#include "planning/frenet_converter.hpp"


class CartesianTrajectory {
    public:
        CartesianTrajectory();
        Cartesian_trajectory generate_trajectory(const Frenet_frame_trajectory& fre_traj,const Reference_line& ref_line);
        
    private:

};