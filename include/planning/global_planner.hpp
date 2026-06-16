#include <vector>
#include "carla_my_controller/segmentmap.hpp"
#include <unordered_set>
#include <unordered_map>

class A_star{
    public:
        A_star();
        void set_start_node(const Node& node);
        void set_goal_node(const Node& node);
        std::vector<Segment> plan_path(const SegmentMap& segment_map);

        double calc_distance(const Node& a, const Node& b);
        //获取邻接节点
        std::vector<Node> get_neighbors(const Node& current_node);


        //使用邻接表方式获取邻近节点

    private:
        Node start_node;
        Node goal_node;
        std::vector<Segment> path;
};