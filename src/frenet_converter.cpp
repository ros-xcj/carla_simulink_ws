
FrenetConverter::FrenetConverter(){
    std::cout << "坐标转换" << std::endl;
}

Frenet_frame_point FrenetConverter::Transfrom_to_frenet(const VehicleState& ego,const ReferenceLine& ref_line){
    Frenet_frame_point fre_point_;
    reference_point_  ref_p = ref_line.matching_point(ego);
    if (!is_valid(ref_p)) {
        return fre_point;
    }
    
    
    double tx = cos(ref_p.theta);
    double ty = sin(ref_p.theta);

    //自车到投影点的向量
    double dx = ego.x - ref_p.x;
    double dy = ego.y - ref_p.y;
    //横向坐标和纵向坐标
    double fre_l = dx * (-ty) + dy * tx;
    double s = ref_p.s;
    
    //自车速度分解
    double vx = ego.v * cos(ego.yaw);
    double vy = ego.v * sin(ego.yaw);

    double fre_lv_dot = vx*(-ty)+vy*tx;
    double fre_sv_dot = vx*tx + vy*ty;

    //加速度分解
    double ax = ego.a * cos(ego.yaw);
    double ay = ego.a * sin(ego.yaw);
    
    double fre_la_dot = ax*(-ty)+ay*tx;
    double fre_sa_dot = ax*tx + ay*ty;

    fre_point.s = s;
    fre_point.l = fre_l;
    fre_point.s_dot = fre_sv_dot;
    fre_point.l_dot = fre_lv_dot;
    fre_point.s_ddot = fre_sa_dot;
    fre_point.l_ddot = fre_la_dot;

    return fre_point;
}


cartesian_trajectory_ FrenetConverter::Transfrom_to_cartesian(const Frenet_frame_trajectory& fre_traj,const ReferenceLine& ref_line){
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
