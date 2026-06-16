#include "planning/common.hpp"
#include <vector>
#include "planning/global_planner.hpp"

class ReferenceLine{
    public:
        ReferenceLine();
        void build_reference_line(const std::vector<segment>& path_segments);
        std::vector<refrence_point_> get_reference_line() const;
        reference_point_ get_point_at_s(double s) const;
        reference_point_ match_point(const VehicleState& state) const;

    private:
        std::vector<refrence_point_> reference_line_;
        double total_length_;
        double calc_distance(const refrence_point_& a, const refrence_point_& b);
};