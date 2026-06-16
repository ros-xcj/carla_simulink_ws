#include<vector>

struct refrence_point_{
    double x;
    double y;
    double theta;
    double s;
    double kappa;
};
struct Point{
    double x;
    double y;
};


struct Frenet_frame_point{
    double s;
    double l;
    double s_dot;
    double l_dot;
    double s_ddot;
    double l_ddot;
};

struct Frenet_frame_trajectory{
    std::vector<double> t;
    std::vector<double> s;
    std::vector<double> l;
    std::vector<double> s_dot;
    std::vector<double> l_dot;
    std::vector<double> s_ddot;
    std::vector<double> l_ddot;
};

struct cartesian_point_{
    double t;
    double x;
    double y;
    double yaw;
    double v;
    double a;
    double kappa;
};

struct cartesian_trajectory_{
    std::vector<cartesian_point_> points;
    
};

struct VehicleState{
    double x;
    double y;
    double yaw;
    double v;
    double a;
};

struct Controll_point{
    double t;
    double a;
    double delta;
};

struct Controll_trajectory{
    std::vector<Controll_point> points;
};

struct smooth_point{
    double t;
    double x;
    double y;
    double yaw;
    double v;
    double a;
    double kappa;
};
struct smooth_trajectory{
    std::vector<smooth_point> points;
};