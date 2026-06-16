
#include "planning/common.hpp"
#include "planning/reference_line.hpp"
#include "global_planner.hpp"


class FrenetTrajectory{
    public:
        FrenetTrajectory();
        //五次多项式
        void calc_five_(const double x0, const double dx0,const double ddx0,
                        const double x1, const double dx1,const double ddx1, 
                        const double T);

        double eval_(const double t) const;
        double eval_d(const double t) const;
        double eval_dd(const double t) const;

        Frenet_frame_trajectory generate_trajectory(const double x0, const double dx0,const double ddx0,
                        const double x1, const double dx1,const double ddx1, 
                        const double T,double dt);

    private:
        std::array<double,6> coeff_s;
        std::array<double,6> coeff_l;
}