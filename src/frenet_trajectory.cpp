

FrenetTrajectory::FrenetTrajectory(){
    std::cout << "轨迹生成" << std::endl;
}
//五次多项式 纵向
void FrenetTrajectory::calc_five_s(const double x0, const double dx0,const double ddx0,
                const double x1, const double dx1,const double ddx1, 
                const double T){

    
    if (T <= 1e-6) return;
    coeff_s[0] = x0;
    coeff_s[1] = dx0;
    coeff_s[2] = ddx0 / 2;

    double T2 = T * T;
    double T3 = T2 * T;
    double T4 = T3 * T;
    double T5 = T4 * T;

    
    Eigen::Matrix3d A;
    Eigen::Vector3d B;

    A << T3,T4,T5,
        3*T2,4*T3,5*T4,
        6*T,12*T2,20*T3;

    B << x1 - (x0 + dx0 * T + ddx0 * T2),
         dx1 - (dx0 + ddx0 * T),
         ddx1 - ddx0;

    Eigen::Vector3d x = A.colPivHouseholderQr().solve(B);

    coeff_s[3] = x[0];
    coeff_s[4] = x[1];
    coeff_s[5] = x[2];

}

double FrenetTrajectory::eval_s(const double t) const{
    return coeff_s[0] + coeff_s[1] * t + coeff_s[2] * t*t + coeff_s[3] * t*t*t +coeff_s[4] * t*t*t*t + coeff_s[5] * t*t*t*t*t;
}
double FrenetTrajectory::eval_ds(const double t) const{
    return coeff_s[1] + 2 * coeff_s[2] * t + 3 * coeff_s[3] * t*t + 4 * coeff_s[4] * t*t*t + 5 * coeff_s[5] * t*t*t*t;
}
double FrenetTrajectory::eval_dds(const double t) const{
    return 2 * coeff_s[2] + 6 * coeff_s[3] * t + 12 * coeff_s[4] * t*t + 20 * coeff_s[5] * t*t*t;
}
//五次多项式 横向
void FrenetTrajectory::calc_five_l(const double x0, const double dx0,const double ddx0,
                const double x1, const double dx1,const double ddx1, 
                const double T){

    
    if (T <= 1e-6) return;
    coeff_l[0] = x0;
    coeff_l[1] = dx0;
    coeff_l[2] = ddx0 / 2;

    double T2 = T * T;
    double T3 = T2 * T;
    double T4 = T3 * T;
    double T5 = T4 * T;

    
    Eigen::Matrix3d A;
    Eigen::Vector3d B;

    A << T3,T4,T5,
        3*T2,4*T3,5*T4,
        6*T,12*T2,20*T3;

    B << x1 - (x0 + dx0 * T + ddx0 * T2),
         dx1 - (dx0 + ddx0 * T),
         ddx1 - ddx0;

    Eigen::Vector3d x = A.colPivHouseholderQr().solve(B);

    coeff_l[3] = x[0];
    coeff_l[4] = x[1];
    coeff_l[5] = x[2];

}

double FrenetTrajectory::eval_l(const double t) const{
    return coeff_l[0] + coeff_l[1] * t + coeff_l[2] * t*t + coeff_l[3] * t*t*t +coeff_l[4] * t*t*t*t + coeff_l[5] * t*t*t*t*t;
}
double FrenetTrajectory::eval_dl(const double t) const{
    return coeff_l[1] + 2 * coeff_l[2] * t + 3 * coeff_l[3] * t*t + 4 * coeff_l[4] * t*t*t + 5 * coeff_l[5] * t*t*t*t;
}
double FrenetTrajectory::eval_ddl(const double t) const{
    return 2 * coeff_l[2] + 6 * coeff_l[3] * t + 12 * coeff_l[4] * t*t + 20 * coeff_l[5] * t*t*t;
}

Frenet_frame_trajectory FrenetTrajectory::generate_trajectory(const Frenet_frame_point& current, const Frenet_frame_point& target,const double T,double dt){

    Frenet_frame_trajectory fre_traj;
    fre_traj.t.clear();
    fre_traj.s.clear();
    fre_traj.l.clear();
    fre_traj.s_dot.clear();
    fre_traj.l_dot.clear();
    fre_traj.s_ddot.clear();
    fre_traj.l_ddot.clear();

    //横向轨迹
    calc_five_l(current.l,current.l_dot,current.l_ddot,
                target.l,target.l_dot,target.l_ddot,
                T);
    calc_five_s(current.s,current.s_dot,current.s_ddot,
                target.s,target.s_dot,target.s_ddot, T);

    for(double t = 0; t< T + 1e-6; t+= dt){
        double s = eval_s(t);
        double l = eval_l(t);
        double s_dot = eval_ds(t);
        double l_dot = eval_dl(t);
        double s_ddot = eval_dds(t);
        double l_ddot = eval_ddl(t);
        fre_traj.t.push_back(t);
        fre_traj.s.push_back(s);
        fre_traj.l.push_back(l);
        fre_traj.s_dot.push_back(s_dot);
        fre_traj.l_dot.push_back(l_dot);    
        fre_traj.s_ddot.push_back(s_ddot);
        fre_traj.l_ddot.push_back(l_ddot);

    }

    return fre_traj;





    

        
}