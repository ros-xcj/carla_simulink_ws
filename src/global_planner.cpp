
using p = std::pair<double,Node>

//哈希表必备等号运算符重载
bool operator==(const Node& a, const Node& b){
    return a.id == b.id;
}
struct NodeHash{
    std::size_t operator()(const Node& n)const{
        return std::hash<int>()(n.id);
    } 
};

A_star::A_star() {
    std::cout << "全局规划器已初始化" << std::endl;
}

void A_star::set_start_node(const Node& node){
    start_node = node;
}

void A_star::set_goal_node(const Node& node){
    goal_node = node;
}

std::vector<Segment> A_star::plan_path(const SegmentMap& segment_map){
   

    if (start_node.x < 0 || start_node.x >= segment_map.get_width() || start_node.y < 0 || start_node.y >= segment_map.get_height() ||
        goal_node.x < 0 || goal_node.x >= segment_map.get_width() || goal_node.y < 0 || goal_node.y >= segment_map.get_height()) {
        std::cerr << "起点或终点坐标超出地图范围！" << std::endl;
        return {};
    }

    std::priority_queue<p , std::vector<p>, std::greater<p>> open_list;
    std::unordered_set<Node,NodeHash> closed_list;
    std::unordered_map<Node,double,NodeHash> g_score;
    std::unordered_map<Node,Node,NodeHash>came_from;

    g_score[start_node] = 0.0;
    came_from[start_node] = start_node;
    double start_node_f = g_score[start_node] + calc_distance(start_node,goal_node);
    open_list.emplace(start_node_f,start_node);

    while(!open_list.empty()){
        Node current_node = open_list.top().second;
        open_list.pop();
        std::vector<Node> neighbors = get_neighbors(current_node);
        if (closed_list.count(current_node)) continue;
        closed_list.insert(current_node);
        //路径回溯
        if(current_node.id == goal_node.id){
            std::vector<Segment> path;
            for (Node cur = goal_node; cur.id != start_node.id; cur = came_from[cur]){
                path.emplace_back(came_from[cur],cur);
            }
            std::reverse(path.begin(),path.end());
            return path;
        }
        //遍历邻近节点
        for(auto& n : neighbors){
            if(closed_list.count(n)) continue;
            if(!g_score.count(current_node)) continue;


            double tentative_g = g_score[current_node] + calc_distance(current_node,n);
            if(!g_score.count(n) || tentative_g < g_score[n]){
                came_from[n] = current_node;
                g_score[n] = tentative_g;
                double f_ = g_score[n] + calc_distance(n,goal_node);
                open_list.emplace(f_,n);
            }
        }
        




        
    }

    return {};

    


    

}

double A_star::calc_distance(const Node& a, const Node& b){
    double x_diff = a.x -b.x;
    double y_diff = a.y -b.y;
    double distance = sqrt(x_diff*x_diff + y_diff*y_diff);
    return distance;
}


//获取邻近节点
std::vector<Node> A_star::get_neighbors(const Node& current_node){
    std::vector<Node> neighbors;
    for(auto& seg : segment_map.segments){
        if(seg.start.id == current_node.id){
            neighbors.push_back(seg.end);
        }
    }
    return neighbors;
}