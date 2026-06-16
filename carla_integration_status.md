# CARLA 仿真整合状态报告

本项目 (`my_robot/planning`) 旨在于 CARLA 仿真环境中实现基于 ROS 2 的自动驾驶规控（Planning & Control）模块。经过对目前代码库的全面审阅，我们梳理了目前的开发进度（已实现的功能）以及距离在 CARLA 中成功运行还缺失的核心步骤和待修复的 Bug。

## 1. 目前已实现的功能（Progress）

项目当前已经搭建起了一个相对完整的自动驾驶局部规划和控制的算法骨架，主要包含以下几个部分：

*   **ROS 2 基础框架**：
    *   在 `main.cpp` 中搭建了 `planning_node` 节点，支持接收里程计（`/odom`）、初始位姿（`/initialpose`）、目标位姿（`/goal_pose`）。
    *   实现了通过 `carla_msgs::msg::CarlaEgoVehicleControl` 控制话题直接向 CARLA 下发油门、刹车和转向命令。
    *   构建了 20Hz (50ms) 的定时器触发主控循环。
*   **全局路径规划**：
    *   实现了基于离散路段（Segment）的 A* (A-Star) 全局寻路算法 (`global_planner.cpp`)。
*   **参考线与坐标系转换**：
    *   具备将全局路径点转换为平滑参考线的能力 (`reference_line.cpp`)。
    *   实现了 Cartesian (笛卡尔坐标系) 与 Frenet (自然坐标系) 之间的相互转换运算 (`frenet_converter.cpp`)。
*   **轨迹规划器 (Frenet 空间)**：
    *   在 Frenet 空间中，利用五次多项式（`frenet_trajectory.cpp`）生成不同横向偏移的候选轨迹丛。
    *   利用动态规划 (DP Planner) 结合代价函数（参考线代价、障碍物距离、舒适度、速度差异）选出最优的局部轨迹 (`DP_planner.cpp`)。
*   **轨迹平滑**：
    *   使用二次规划 (QP) 及 OSQP 求解器，分别对横向（x, y）和纵向（速度、加速度）进行了轨迹平滑约束 (`controll_trojectory.cpp`)。
*   **纵横向控制器**：
    *   **纵向控制**：实现了 PID 控制器计算目标加速度，并映射为汽车的油门（throttle）和刹车（brake）指令。
    *   **横向控制**：实现了 LQR（线性二次型调节器）控制器，基于当前横向偏差和航向角偏差计算期望前轮转角（steer）。

---

## 2. 距离成功运行还缺失的步骤（TODO）

虽然算法框架已经具备，但是距离能在 CARLA 中跑通，还需要解决大量的**代码层 Bug**、**逻辑断层**以及**仿真环境的接口对接**问题。

### 阶段 1：修复代码层面的编译错误和语法 Bug
当前代码在编译阶段会直接报错，无法生成可执行文件，需要先进行如下修复：
1.  **`main.cpp` 中的语法错误**：
    *   第 68 行：`std::vector<refrence_point_> reference_line_points` 缺少分号 `;`。
    *   第 172 行：使用了未定义的变量 `smooth_traj`，其实际定义的变量名为 `smooth_traj_`，应改为 `smooth_traj_.points.size() < 2`。
2.  **`frenet_converter.cpp` 中的语法与逻辑错误**：
    *   第 3 行：`std::cout << 坐标转换 << std::endl;` 缺少字符串双引号，应为 `"坐标转换"`。
    *   第 8 行：`ReferenceLine.matching_point(ego);`，`ReferenceLine` 是一个类而不是实例，并且当前上下文中 `FrenetConverter` 没有获取参考线的途径，需要通过传参（例如 `Transfrom_to_frenet(const VehicleState& ego, const ReferenceLine& ref_line)`）将参考线实例传入。
    *   第 9 行：`is_valid(ref_p)` 未定义，需要补充判断点是否有效的逻辑。
    *   第 10、38-43 行：变量名拼写错误，误将 `fre_point_` 写为 `fre_point`。

### 阶段 2：补齐核心逻辑断层
算法模块间目前有些“各自为战”，在主循环中没有被完整地串联起来：
1.  **全局规划的触发时机缺失**：
    *   当前虽然在回调函数中接收了 `goal_pose`，但是 `build_reference_line()`（内部调用 A* 并生成参考线）**在代码中从未被调用**。
    *   需要在接收到新目标点时（或启动时），检查起终点并调用 `build_reference_line()`，否则主控循环将没有参考线可循。
2.  **没有地图拓扑数据（Segment Map为空）**：
    *   `segment_map` 对象被创建，但没有任何地方为其填充 CARLA 的路网拓扑。
    *   如果不读取 CARLA 的 OpenDRIVE 地图或者没有提供人工标注的路点，A* 算法将直接返回空路径。
3.  **障碍物感知模块完全缺失**：
    *   目前在 DP 规划器中传入的是空数组：`std::vector<Frenet_frame_point> dummy_obs_;`。这导致车辆是“盲开”的。
    *   需要从 CARLA ROS Bridge 获取周边车辆、行人的目标检测或真值信息（如 `/carla/ego_vehicle/objects`），将其投影至 Frenet 坐标系作为障碍物输入给规划器。

### 阶段 3：CARLA 仿真环境对接与联调
为了在 CARLA 里成功跑起来，你还需要完成环境集成：
1.  **CARLA 局部地图解析**：
    *   CARLA 提供了 `carla_waypoint_types` 或 OpenDRIVE 地图。你需要一个独立的 ROS 2 节点或者在现有节点中集成 Carla Map API，用于生成 `segment_map`。
    *   替代方案：使用 CARLA ROS Bridge 自带的 `carla_ad_agent` 所发布的全局路由（`/carla/ego_vehicle/waypoints`），将其平滑后直接作为你的参考线，从而跳过你自己写的 A* 离散图搜索（如果是为了快速验证局部规划的话）。
2.  **定位数据的同步**：
    *   检查 `/odom` 的来源是来自于 CARLA 的真值还是你自己的融合定位。如果是 CARLA 的 Ground Truth，你需要确保其坐标系（通常是 Unreal 的左手系或 ROS 的右手系转换）与你规划算法所使用的坐标系一致。
3.  **调试闭环（Closed-loop Testing）**：
    *   需要创建一个 Launch 文件，将 `carla_ros_bridge` 和本项目的 `planning_node` 一并启动。
    *   在 RViz 中实现可视化（发布 Marker、Path），将你的 Reference Line、Local Trajectory 画出来，方便排查由于 LQR 参数或多项式插值带来的轨迹抖动或者翻车问题。

## 3. 下一步建议行动计划

1.  **立刻执行**：修复 `main.cpp` 和 `frenet_converter.cpp` 中的 C++ 编译级错误，确保 `colcon build` 能够通过。
2.  **重构主状态机**：在 `timer_callback` 中加入清晰的状态机（如：`WAITING_FOR_GOAL` -> `PLANNING_GLOBAL` -> `TRACKING_LOCAL`），并在正确的状态下调用全局规划和局部规划。
3.  **接入地图 API**：设计一个简单的地图接口，人工预制几条线段测试 A*，或者彻底订阅 CARLA 的路径点作为你的参考线。
