


cartesian_trajectory_ CartesianTrajectory::generate_trajectory(const Frenet_frame_trajectory& fre_traj,const ReferenceLine& ref_line){
    cartesian_trajectory_ cart_traj;
    cart_traj.points.resize(fre_traj.s.size());

    for (size_t i = 0; i < fre_traj.s.size(); ++i) {
        reference_point_ ref = ref_line.get_point_at_s(fre_traj.s[i]);

        cartesian_point_& p = cart_traj.points[i];

        // 横向法向量
        double nx = -std::sin(ref.theta);
        double ny =  std::cos(ref.theta);

        // 笛卡尔坐标
        p.x = ref.x + fre_traj.l[i] * nx;
        p.y = ref.y + fre_traj.l[i] * ny;

        // 航向角
        p.yaw = ref.theta +
                std::atan2(fre_traj.l_dot[i],
                           fre_traj.s_dot[i] + 1e-6);

        // 速度与加速度
        p.v = fre_traj.s_dot[i];
        p.a = fre_traj.s_ddot[i];
        p.t = fre_traj.t[i];
    }

    return cart_traj;
}
