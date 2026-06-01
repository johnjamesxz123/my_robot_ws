// #include "astar_planner.h"
// #include <pluginlib/class_list_macros.h>
// #include <tf2/LinearMath/Quaternion.h>
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// // 注册插件
// PLUGINLIB_EXPORT_CLASS(astar_planner::AstarPlanner, nav_core::BaseGlobalPlanner)

// namespace astar_planner {

// AstarPlanner::AstarPlanner() : initialized_(false) {}

// AstarPlanner::AstarPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros) : initialized_(false) {
//     initialize(name, costmap_ros);
// }

// void AstarPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) {
//     if (!initialized_) {
//         costmap_ros_ = costmap_ros;
//         costmap_ = costmap_ros_->getCostmap();
//         width = costmap_->getSizeInCellsX();
//         height = costmap_->getSizeInCellsY();
//         map_size = width * height;
//         OGM.resize(map_size);

//         for (int i = 0; i < width; i++) {
//             for (int j = 0; j < height; j++) {
//                 unsigned int cost = static_cast<int>(costmap_->getCost(i, j));
//                 // 仅当代价较小且不是致命障碍物时视为可行走区域
//                 if (cost < costmap_2d::INSCRIBED_INFLATED_OBSTACLE) 
//                     OGM[j * width + i] = true;
//                 else 
//                     OGM[j * width + i] = false;
//             }
//         }

//         frame_id_ = costmap_ros->getGlobalFrameID();
//         ros::NodeHandle private_nh("~/" + name);
//         plan_pub_ = private_nh.advertise<nav_msgs::Path>("plan", 1);
        
//         initialized_ = true;
//     } else {
//         ROS_WARN("This planner has already been initialized... doing nothing");
//     }
// }

// bool AstarPlanner::makePlan(const geometry_msgs::PoseStamped& start, 
//                             const geometry_msgs::PoseStamped& goal, 
//                             std::vector<geometry_msgs::PoseStamped>& plan) {
//     if (!initialized_) {
//         ROS_ERROR("The planner has not been initialized.");
//         return false;
//     }

//     double wx = start.pose.position.x;
//     double wy = start.pose.position.y;
//     unsigned int start_x, start_y;
//     costmap_->worldToMap(wx, wy, start_x, start_y);
//     int start_index = costmap_->getIndex(start_x, start_y);

//     wx = goal.pose.position.x;
//     wy = goal.pose.position.y;
//     unsigned int goal_x, goal_y;
//     costmap_->worldToMap(wx, wy, goal_x, goal_y);
//     int goal_index = costmap_->getIndex(goal_x, goal_y);

//     std::vector<float> gCosts(map_size, infinity);
//     std::vector<int> cameFrom(map_size, -1);
//     std::multiset<Node> priority_costs;

//     gCosts[start_index] = 0;
//     Node currentNode;
//     currentNode.index = start_index;
//     currentNode.cost = 0;
//     priority_costs.insert(currentNode);

//     plan.clear();
//     double R_total = getDistance(start_index, goal_index); // 用于动态权重

//     while (!priority_costs.empty()) {
//         currentNode = *priority_costs.begin();
//         priority_costs.erase(priority_costs.begin());

//         if (currentNode.index == goal_index) break;

//         std::vector<int> neighborIndexes = get_neighbors(currentNode.index);

//         for (int next_index : neighborIndexes) {
//             double move_cost = getMoveCost(currentNode.index, next_index);
//             double tentative_gCost = gCosts[currentNode.index] + move_cost;

//             if (tentative_gCost < gCosts[next_index]) {
//                 cameFrom[next_index] = currentNode.index;
//                 gCosts[next_index] = tentative_gCost;

//                 // 改进1: 动态权重 ω = 1 + r/R
//                 double r_dist = getDistance(next_index, goal_index);
//                 double omega = 1.0 + (r_dist / (R_total + 1e-6));

//                 // 改进2: 方向一致性惩罚
//                 double cos_theta = 0.0;
//                 if (cameFrom[currentNode.index] != -1) {
//                     unsigned int px, py, cx, cy, gx, gy;
//                     costmap_->indexToCells(cameFrom[currentNode.index], px, py);
//                     costmap_->indexToCells(next_index, cx, cy);
//                     costmap_->indexToCells(goal_index, gx, gy);
                    
//                     double ax = cx - px, ay = cy - py; // Search vector a
//                     double bx = gx - px, by = gy - py; // Move vector b
//                     double dot_product = ax * bx + ay * by;
//                     double mag_a = std::hypot(ax, ay);
//                     double mag_b = std::hypot(bx, by);
//                     if (mag_a > 0 && mag_b > 0) {
//                         cos_theta = dot_product / (mag_a * mag_b);
//                     }
//                 }
//                 double h_1 = getHeuristic(next_index, goal_index) - cos_theta;

//                 // 改进3: 障碍物惩罚项 q (基于Costmap代价值)
//                 unsigned int nx, ny;
//                 costmap_->indexToCells(next_index, nx, ny);
//                 double costmap_val = costmap_->getCost(nx, ny);
//                 double q_penalty = (costmap_val / 254.0) * 5.0; // 离障碍物越近代价越大

//                 // 总评估函数 f(n) = g(n) + ω * h1(n) + q
//                 Node nextNode;
//                 nextNode.index = next_index;
//                 nextNode.cost = gCosts[next_index] + omega * h_1 + q_penalty;
                
//                 priority_costs.insert(nextNode);
//             }
//         }
//     }

//     if (cameFrom[goal_index] == -1) {
//         ROS_WARN("Goal not reachable, failed making a global path.");
//         return false;
//     }

//     // 回溯路径
//     std::vector<int> rawPath;
//     int curr = goal_index;
//     while (curr != -1) {
//         rawPath.push_back(curr);
//         curr = cameFrom[curr];
//     }
//     std::reverse(rawPath.begin(), rawPath.end());

//     // 改进4: 剔除冗余节点 (视线法)
//     std::vector<int> simplifiedPath = removeRedundantNodes(rawPath);

//     // 改进5: B-样条曲线平滑
//     plan = smoothPathBSpline(simplifiedPath, goal);

//     publishPlan(plan);
//     return true;
// }

// // 改进1: 16邻域搜索
// std::vector<int> AstarPlanner::get_neighbors(int current_cell) {
//     std::vector<int> neighborIndexes;
//     unsigned int cx, cy;
//     costmap_->indexToCells(current_cell, cx, cy);

//     // 16 邻域的偏移量 dx, dy
//     int dx[16] = {0, 1, 1, 1, 0, -1, -1, -1,  1, 2, 2, 1, -1, -2, -2, -1};
//     int dy[16] = {1, 1, 0, -1, -1, -1, 0, 1,  2, 1, -1, -2, -2, -1, 1, 2};

//     for (int i = 0; i < 16; i++) {
//         int nx = static_cast<int>(cx) + dx[i];
//         int ny = static_cast<int>(cy) + dy[i];

//         if (isInBounds(nx, ny)) {
//             int nextIndex = costmap_->getIndex(nx, ny);
//             if (OGM[nextIndex]) { // 确保终点无障碍
//                 // 对于跳跃节点，确保连线无碰撞
//                 if (std::abs(dx[i]) + std::abs(dy[i]) > 2) {
//                     if (isLineOfSightFree(current_cell, nextIndex)) {
//                         neighborIndexes.push_back(nextIndex);
//                     }
//                 } else {
//                     neighborIndexes.push_back(nextIndex);
//                 }
//             }
//         }
//     }
//     return neighborIndexes;
// }

// double AstarPlanner::getMoveCost(int firstIndex, int secondIndex) {
//     unsigned int x1, y1, x2, y2;
//     costmap_->indexToCells(firstIndex, x1, y1);
//     costmap_->indexToCells(secondIndex, x2, y2);
//     return std::hypot(static_cast<double>(x1) - x2, static_cast<double>(y1) - y2);
// }

// double AstarPlanner::getHeuristic(int cell_index, int goal_index) {
//     return getDistance(cell_index, goal_index);
// }

// double AstarPlanner::getDistance(int idx1, int idx2) {
//     unsigned int x1, y1, x2, y2;
//     costmap_->indexToCells(idx1, x1, y1);
//     costmap_->indexToCells(idx2, x2, y2);
//     return std::hypot(static_cast<double>(x1) - x2, static_cast<double>(y1) - y2);
// }

// bool AstarPlanner::isInBounds(int x, int y) {
//     return (x >= 0 && y >= 0 && x < width && y < height);
// }

// // Bresenham 画线算法判断视线是否受阻
// bool AstarPlanner::isLineOfSightFree(int idx1, int idx2) {
//     unsigned int x1, y1, x2, y2;
//     costmap_->indexToCells(idx1, x1, y1);
//     costmap_->indexToCells(idx2, x2, y2);

//     int dx = std::abs((int)x2 - (int)x1);
//     int dy = std::abs((int)y2 - (int)y1);
//     int x = x1, y = y1;
//     int n = 1 + dx + dy;
//     int x_inc = (x2 > x1) ? 1 : -1;
//     int y_inc = (y2 > y1) ? 1 : -1;
//     int error = dx - dy;
//     dx *= 2; dy *= 2;

//     for (; n > 0; --n) {
//         int current_idx = costmap_->getIndex(x, y);
//         if (!OGM[current_idx] || costmap_->getCost(x,y) >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) 
//             return false;
            
//         if (error > 0) {
//             x += x_inc;
//             error -= dy;
//         } else {
//             y += y_inc;
//             error += dx;
//         }
//     }
//     return true;
// }

// // 改进4: 贪心法剔除冗余节点
// std::vector<int> AstarPlanner::removeRedundantNodes(const std::vector<int>& path) {
//     if (path.size() <= 2) return path;
    
//     std::vector<int> optimized_path;
//     optimized_path.push_back(path.front());
    
//     int current_idx = 0;
//     while (current_idx < path.size() - 1) {
//         int next_idx = current_idx + 1;
//         // 寻找能直接到达的最远节点
//         for (int j = path.size() - 1; j > current_idx; --j) {
//             if (isLineOfSightFree(path[current_idx], path[j])) {
//                 next_idx = j;
//                 break;
//             }
//         }
//         optimized_path.push_back(path[next_idx]);
//         current_idx = next_idx;
//     }
//     return optimized_path;
// }

// // 改进5: 三次 B-样条曲线生成
// std::vector<geometry_msgs::PoseStamped> AstarPlanner::smoothPathBSpline(const std::vector<int>& path, const geometry_msgs::PoseStamped& goal) {
//     std::vector<geometry_msgs::PoseStamped> smooth_plan;
//     ros::Time plan_time = ros::Time::now();
    
//     if (path.size() < 4) { // 控制点不足以生成良好的三次B样条，回退为直线
//         for (int idx : path) {
//             unsigned int mx, my;
//             costmap_->indexToCells(idx, mx, my);
//             double wx, wy;
//             costmap_->mapToWorld(mx, my, wx, wy);
//             geometry_msgs::PoseStamped pose = goal;
//             pose.header.stamp = plan_time;
//             pose.pose.position.x = wx;
//             pose.pose.position.y = wy;
//             smooth_plan.push_back(pose);
//         }
//         return smooth_plan;
//     }

//     // 提取控制点坐标
//     std::vector<std::pair<double, double>> P;
//     for (int idx : path) {
//         unsigned int mx, my;
//         costmap_->indexToCells(idx, mx, my);
//         double wx, wy;
//         costmap_->mapToWorld(mx, my, wx, wy);
//         P.push_back({wx, wy});
//     }

//     // 简化的均匀 B-样条插值 (Uniform Cubic B-Spline)
//     // 为保证端点插值，在起终点各复制控制点
//     P.insert(P.begin(), P.front());
//     P.push_back(P.back());

//     int resolution = 10; // 每两点间的插值数量
//     for (size_t i = 1; i < P.size() - 2; ++i) {
//         for (int j = 0; j <= resolution; ++j) {
//             double u = (double)j / resolution;
//             double u2 = u * u;
//             double u3 = u2 * u;

//             // B-样条基函数矩阵计算
//             double b0 = (-u3 + 3*u2 - 3*u + 1) / 6.0;
//             double b1 = (3*u3 - 6*u2 + 4) / 6.0;
//             double b2 = (-3*u3 + 3*u2 + 3*u + 1) / 6.0;
//             double b3 = u3 / 6.0;

//             double x = b0*P[i-1].first + b1*P[i].first + b2*P[i+1].first + b3*P[i+2].first;
//             double y = b0*P[i-1].second + b1*P[i].second + b2*P[i+1].second + b3*P[i+2].second;

//             geometry_msgs::PoseStamped pose = goal;
//             pose.header.stamp = plan_time;
//             pose.pose.position.x = x;
//             pose.pose.position.y = y;
//             smooth_plan.push_back(pose);
//         }
//     }
    
//     // 确保终点被完全包含
//     smooth_plan.push_back(goal);

//     // 计算方向 (yaw)
//     for (size_t i = 0; i < smooth_plan.size() - 1; i++) {
//         double dx = smooth_plan[i+1].pose.position.x - smooth_plan[i].pose.position.x;
//         double dy = smooth_plan[i+1].pose.position.y - smooth_plan[i].pose.position.y;
//         double yaw = std::atan2(dy, dx);
//         tf2::Quaternion q;
//         q.setRPY(0, 0, yaw);
//         smooth_plan[i].pose.orientation = tf2::toMsg(q);
//     }

//     return smooth_plan;
// }

// void AstarPlanner::publishPlan(const std::vector<geometry_msgs::PoseStamped>& path) {
//     if (!initialized_) return;
//     nav_msgs::Path gui_path;
//     gui_path.poses.resize(path.size());
//     gui_path.header.frame_id = frame_id_;
//     gui_path.header.stamp = ros::Time::now();
//     for (unsigned int i = 0; i < path.size(); i++) {
//         gui_path.poses[i] = path[i];
//     }
//     plan_pub_.publish(gui_path);
// }

// }; // namespace astar_planner
#include "astar_planner.h"
#include <pluginlib/class_list_macros.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// 注册插件
PLUGINLIB_EXPORT_CLASS(astar_planner::AstarPlanner, nav_core::BaseGlobalPlanner)

namespace astar_planner {

AstarPlanner::AstarPlanner() : initialized_(false) {}

AstarPlanner::AstarPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros) : initialized_(false) {
    initialize(name, costmap_ros);
}

void AstarPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) {
    if (!initialized_) {
        costmap_ros_ = costmap_ros;
        costmap_ = costmap_ros_->getCostmap();
        width = costmap_->getSizeInCellsX();
        height = costmap_->getSizeInCellsY();
        map_size = width * height;

        frame_id_ = costmap_ros->getGlobalFrameID();
        ros::NodeHandle private_nh("~/" + name);
        plan_pub_ = private_nh.advertise<nav_msgs::Path>("plan", 1);
        
        initialized_ = true;
        ROS_INFO("Improved A* Global Planner Initialized Successfully.");
    } else {
        ROS_WARN("This planner has already been initialized... doing nothing");
    }
}

bool AstarPlanner::makePlan(const geometry_msgs::PoseStamped& start, 
                            const geometry_msgs::PoseStamped& goal, 
                            std::vector<geometry_msgs::PoseStamped>& plan) {
    if (!initialized_) {
        ROS_ERROR("The planner has not been initialized.");
        return false;
    }

    double wx = start.pose.position.x;
    double wy = start.pose.position.y;
    unsigned int start_x, start_y;
    costmap_->worldToMap(wx, wy, start_x, start_y);
    int start_index = costmap_->getIndex(start_x, start_y);

    wx = goal.pose.position.x;
    wy = goal.pose.position.y;
    unsigned int goal_x, goal_y;
    costmap_->worldToMap(wx, wy, goal_x, goal_y);
    int goal_index = costmap_->getIndex(goal_x, goal_y);

    std::vector<float> gCosts(map_size, infinity);
    std::vector<int> cameFrom(map_size, -1);
    std::multiset<Node> priority_costs;

    gCosts[start_index] = 0;
    Node currentNode;
    currentNode.index = start_index;
    currentNode.cost = 0;
    priority_costs.insert(currentNode);

    plan.clear();
    double R_total = getDistance(start_index, goal_index); 

    while (!priority_costs.empty()) {
        currentNode = *priority_costs.begin();
        priority_costs.erase(priority_costs.begin());

        if (currentNode.index == goal_index) break;

        std::vector<int> neighborIndexes = get_neighbors(currentNode.index);

        for (int next_index : neighborIndexes) {
            double move_cost = getMoveCost(currentNode.index, next_index);
            double tentative_gCost = gCosts[currentNode.index] + move_cost;

            if (tentative_gCost < gCosts[next_index]) {
                cameFrom[next_index] = currentNode.index;
                gCosts[next_index] = tentative_gCost;

                // 1. 动态权重 ω = 1 + r/R
                double r_dist = getDistance(next_index, goal_index);
                double omega = 1.0 + (r_dist / (R_total + 1e-6));

                // 2. 方向一致性惩罚
                double cos_theta = 0.0;
                if (cameFrom[currentNode.index] != -1) {
                    unsigned int px, py, cx, cy, gx, gy;
                    costmap_->indexToCells(cameFrom[currentNode.index], px, py);
                    costmap_->indexToCells(next_index, cx, cy);
                    costmap_->indexToCells(goal_index, gx, gy);
                    
                    double ax = cx - px, ay = cy - py; 
                    double bx = gx - px, by = gy - py; 
                    double dot_product = ax * bx + ay * by;
                    double mag_a = std::hypot(ax, ay);
                    double mag_b = std::hypot(bx, by);
                    if (mag_a > 0 && mag_b > 0) {
                        cos_theta = dot_product / (mag_a * mag_b);
                    }
                }
                double h_1 = getHeuristic(next_index, goal_index) - cos_theta;

                // 3. 核心改进：非线性障碍物惩罚项 q 
                unsigned int nx, ny;
                costmap_->indexToCells(next_index, nx, ny);
                double costmap_val = costmap_->getCost(nx, ny);
                
                double q_penalty = 0.0;
                if (costmap_val > 0) {
                    // 防线一：使用二次方放大惩罚力度，代价越高，越拒绝通过。
                    // 乘以 30.0 使惩罚显著高于正常移动代价 (通常为 1.0)，迫使路径居中
                    q_penalty = std::pow((costmap_val / 253.0), 2) * 30.0; 
                }

                // 总评估函数 f(n) = g(n) + ω * h1(n) + q
                Node nextNode;
                nextNode.index = next_index;
                nextNode.cost = gCosts[next_index] + omega * h_1 + q_penalty;
                
                priority_costs.insert(nextNode);
            }
        }
    }

    if (cameFrom[goal_index] == -1) {
        ROS_WARN("Improved A*: Goal not reachable.");
        return false;
    }

    // 回溯原始路径
    std::vector<int> rawPath;
    int curr = goal_index;
    while (curr != -1) {
        rawPath.push_back(curr);
        curr = cameFrom[curr];
    }
    std::reverse(rawPath.begin(), rawPath.end());

    // 4. 剔除冗余节点 (启用严格阈值，防线二)
    std::vector<int> simplifiedPath = removeRedundantNodes(rawPath);

    // 5. B-样条曲线平滑 (含防线三)
    plan = smoothPathBSpline(simplifiedPath, goal);

    publishPlan(plan);
    return true;
}

std::vector<int> AstarPlanner::get_neighbors(int current_cell) {
    std::vector<int> neighborIndexes;
    unsigned int cx, cy;
    costmap_->indexToCells(current_cell, cx, cy);

    int dx[16] = {0, 1, 1, 1, 0, -1, -1, -1,  1, 2, 2, 1, -1, -2, -2, -1};
    int dy[16] = {1, 1, 0, -1, -1, -1, 0, 1,  2, 1, -1, -2, -2, -1, 1, 2};

    for (int i = 0; i < 16; i++) {
        int nx = static_cast<int>(cx) + dx[i];
        int ny = static_cast<int>(cy) + dy[i];

        if (isInBounds(nx, ny)) {
            unsigned int cost = costmap_->getCost(nx, ny);
            // 绝不进入粉色或纯黑区域
            if (cost < costmap_2d::INSCRIBED_INFLATED_OBSTACLE) { 
                int nextIndex = costmap_->getIndex(nx, ny);
                // 对于长距离的马步(跳跃)节点，必须检查连线上是否有致命障碍
                if (std::abs(dx[i]) + std::abs(dy[i]) > 2) {
                    if (isLineOfSightFree(current_cell, nextIndex, costmap_2d::INSCRIBED_INFLATED_OBSTACLE)) {
                        neighborIndexes.push_back(nextIndex);
                    }
                } else {
                    neighborIndexes.push_back(nextIndex);
                }
            }
        }
    }
    return neighborIndexes;
}

double AstarPlanner::getMoveCost(int firstIndex, int secondIndex) {
    unsigned int x1, y1, x2, y2;
    costmap_->indexToCells(firstIndex, x1, y1);
    costmap_->indexToCells(secondIndex, x2, y2);
    return std::hypot(static_cast<double>(x1) - x2, static_cast<double>(y1) - y2);
}

double AstarPlanner::getHeuristic(int cell_index, int goal_index) {
    return getDistance(cell_index, goal_index);
}

double AstarPlanner::getDistance(int idx1, int idx2) {
    unsigned int x1, y1, x2, y2;
    costmap_->indexToCells(idx1, x1, y1);
    costmap_->indexToCells(idx2, x2, y2);
    return std::hypot(static_cast<double>(x1) - x2, static_cast<double>(y1) - y2);
}

bool AstarPlanner::isInBounds(int x, int y) {
    return (x >= 0 && y >= 0 && x < width && y < height);
}

// 通用的 Bresenham 视线检测函数
bool AstarPlanner::isLineOfSightFree(int idx1, int idx2, int max_allowed_cost) {
    unsigned int x1, y1, x2, y2;
    costmap_->indexToCells(idx1, x1, y1);
    costmap_->indexToCells(idx2, x2, y2);

    int dx = std::abs((int)x2 - (int)x1);
    int dy = std::abs((int)y2 - (int)y1);
    int x = x1, y = y1;
    int n = 1 + dx + dy;
    int x_inc = (x2 > x1) ? 1 : -1;
    int y_inc = (y2 > y1) ? 1 : -1;
    int error = dx - dy;
    dx *= 2; dy *= 2;

    for (; n > 0; --n) {
        if (costmap_->getCost(x, y) >= max_allowed_cost) {
            return false;
        }
        if (error > 0) {
            x += x_inc;
            error -= dy;
        } else {
            y += y_inc;
            error += dx;
        }
    }
    return true;
}

std::vector<int> AstarPlanner::removeRedundantNodes(const std::vector<int>& path) {
    if (path.size() <= 2) return path;
    
    std::vector<int> optimized_path;
    optimized_path.push_back(path.front());
    
    // 防线二：为了防止直线切入障碍物，冗余点剔除时的安全阈值卡得很严 (例如 100)
    int safe_cost_threshold = 100; 

    int current_idx = 0;
    while (current_idx < path.size() - 1) {
        int next_idx = current_idx + 1;
        for (int j = path.size() - 1; j > current_idx; --j) {
            // 只有当两点之间的直线上所有栅格代价值都小于 safe_cost_threshold 时，才允许拉直
            if (isLineOfSightFree(path[current_idx], path[j], safe_cost_threshold)) {
                next_idx = j;
                break;
            }
        }
        optimized_path.push_back(path[next_idx]);
        current_idx = next_idx;
    }
    return optimized_path;
}

std::vector<geometry_msgs::PoseStamped> AstarPlanner::smoothPathBSpline(const std::vector<int>& path, const geometry_msgs::PoseStamped& goal) {
    std::vector<geometry_msgs::PoseStamped> smooth_plan;
    ros::Time plan_time = ros::Time::now();
    
    auto constructFallback = [&]() {
        std::vector<geometry_msgs::PoseStamped> fallback;
        for (int idx : path) {
            unsigned int mx, my; costmap_->indexToCells(idx, mx, my);
            double wx, wy; costmap_->mapToWorld(mx, my, wx, wy);
            geometry_msgs::PoseStamped pose = goal;
            pose.header.stamp = plan_time; pose.pose.position.x = wx; pose.pose.position.y = wy;
            fallback.push_back(pose);
        }
        return fallback;
    };

    if (path.size() < 4) return constructFallback();

    std::vector<std::pair<double, double>> P;
    for (int idx : path) {
        unsigned int mx, my; costmap_->indexToCells(idx, mx, my);
        double wx, wy; costmap_->mapToWorld(mx, my, wx, wy);
        P.push_back({wx, wy});
    }

    P.insert(P.begin(), P.front());
    P.push_back(P.back());

    int resolution = 10; 
    for (size_t i = 1; i < P.size() - 2; ++i) {
        for (int j = 0; j <= resolution; ++j) {
            double u = (double)j / resolution;
            double u2 = u * u; double u3 = u2 * u;

            double b0 = (-u3 + 3*u2 - 3*u + 1) / 6.0;
            double b1 = (3*u3 - 6*u2 + 4) / 6.0;
            double b2 = (-3*u3 + 3*u2 + 3*u + 1) / 6.0;
            double b3 = u3 / 6.0;

            double x = b0*P[i-1].first + b1*P[i].first + b2*P[i+1].first + b3*P[i+2].first;
            double y = b0*P[i-1].second + b1*P[i].second + b2*P[i+1].second + b3*P[i+2].second;

            // 防线三：一旦切线切到了比较危险的膨胀区 (代价 >= 128)，安全退坡机制生效
            unsigned int mx, my;
            if (costmap_->worldToMap(x, y, mx, my)) {
                if (costmap_->getCost(mx, my) >= 128) {
                    ROS_WARN_THROTTLE(2.0, "B-Spline curve intersects inflation zone! Falling back to raw path.");
                    return constructFallback(); 
                }
            }

            geometry_msgs::PoseStamped pose = goal;
            pose.header.stamp = plan_time;
            pose.pose.position.x = x; pose.pose.position.y = y;
            smooth_plan.push_back(pose);
        }
    }
    
    smooth_plan.push_back(goal);

    // 计算朝向
    for (size_t i = 0; i < smooth_plan.size() - 1; i++) {
        double dx = smooth_plan[i+1].pose.position.x - smooth_plan[i].pose.position.x;
        double dy = smooth_plan[i+1].pose.position.y - smooth_plan[i].pose.position.y;
        double yaw = std::atan2(dy, dx);
        tf2::Quaternion q; q.setRPY(0, 0, yaw);
        smooth_plan[i].pose.orientation = tf2::toMsg(q);
    }
    return smooth_plan;
}

void AstarPlanner::publishPlan(const std::vector<geometry_msgs::PoseStamped>& path) {
    if (!initialized_) return;
    nav_msgs::Path gui_path;
    gui_path.poses.resize(path.size());
    gui_path.header.frame_id = frame_id_;
    gui_path.header.stamp = ros::Time::now();
    for (unsigned int i = 0; i < path.size(); i++) {
        gui_path.poses[i] = path[i];
    }
    plan_pub_.publish(gui_path);
}

}; // namespace astar_planner