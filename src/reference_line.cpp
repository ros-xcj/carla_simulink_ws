ReferenceLine::ReferenceLine() {
    // Constructor implementation (if needed)
}


void ReferenceLine::build_reference_line(const std::vector<segment>& path_segments){
    reference_line_.clear();
    double s = 0.0;

    for (size_t i = 0; i < path_segments.size(); ++i) {
        const auto& seg = path_segments[i];

        // 起点
        double theta = std::atan2(
            seg.end.y - seg.start.y,
            seg.end.x - seg.start.x);

        reference_line_.emplace_back(
            seg.start.x, seg.start.y, theta, s, 0.0);

        double seg_len =
            std::hypot(seg.end.x - seg.start.x,
                       seg.end.y - seg.start.y);

        s += seg_len;

        // 终点
        reference_line_.emplace_back(
            seg.end.x, seg.end.y, theta, s, 0.0);
    }

    total_length_ = s;
}

std::vector<refrence_point_> ReferenceLine::get_reference_line() const {
    
    
    return reference_line_;
}
Point ReferenceLine::project_to_segment(const Point& ego, const Point& a, const Point& b){
    Point matching_point;
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double ego_dx = ego.x - a.x;
    double ego_dy = ego.y - a.y;
    double len2 = dx * dx + dy * dy;
    
    if (len2 < 1e-6) return a;
    double t = (ego_dx * dx + ego_dy * dy) / len2;
    t = std::clamp(t, 0.0, 1.0);
    matching_point.x = a.x + t * dx;
    matching_point.y = a.y + t * dy;
    return matching_point;

}
//差分插值到当前参考线上
reference_point_ ReferenceLine::interpolate(const Point& p,const reference_point_& a,const reference_point_& b,double s) const{
    reference_point_ r{};
    r.x = p.x;
    r.y = p.y;
    r.s = s;

    double ds = b.s - a.s + 1e-9;
    double t = (s - a.s) / ds;

    r.theta = (1 - t) * a.theta + t * b.theta;
    r.kappa = (1 - t) * a.kappa + t * b.kappa;

    return r;
}

reference_point_ ReferenceLine::match_point(const VehicleState& state) const{
    reference_point_ best_point{};
    double min_dist = 1e10;

    for (size_t i = 0; i + 1 < reference_line_.size(); ++i) {
        const auto& a = reference_line_[i];
        const auto& b = reference_line_[i + 1];

        Point p = project_to_segment(
            {state.x, state.y},
            {a.x, a.y},
            {b.x, b.y});

        double dist = calc_distance({state.x, state.y}, p);
        if (dist < min_dist) {
            min_dist = dist;

            double seg_len = calc_distance(a, b);
            double t = seg_len > 1e-6
                ? (calc_distance(a, p) / seg_len)
                : 0.0;

            double s = a.s + t * seg_len;
            best_point = interpolate(p, a, b, s);
        }
    }

    return best_point;
}

reference_point_ ReferenceLine::get_point_at_s(double s) const{
    if(reference_line_.empty()){
        return reference_point_{};
    }
    if (s <= reference_line_.front().s){
        return reference_line_.front();
    }
    if (s >= reference_line_.back().s){
        return reference_line_.back();
    }
    if(s < 0.0 || s > total_length_){
        return reference_point_.back();
    }
    for(size_t i = 0; i+1 < reference_line_.size(); ++i){
        auto& a = reference_line_[i];
        auto& b = reference_line_[i+1];
        if(s >=a.s && s <= b.s){
            double ds = b.s - a.s;
            double ratio = (s - a.s) / ds;
            double x = (1 - ratio) * a.x + ratio * b.x;
            double y = (1 - ratio) * a.y + ratio * b.y;
            double theta = (1 - ratio) * a.theta + ratio * b.theta;
            double kappa = (1 - ratio) * a.kappa + ratio * b.kappa;
            return reference_point_{x, y, theta, s, kappa};
        }
    }
    return reference_point_.back();
}

double ReferenceLine::calc_distance(const refrence_point_& a, const refrence_point_& b) {
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}