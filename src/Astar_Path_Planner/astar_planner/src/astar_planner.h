#ifndef ASTAR_PLANNER_H
#define ASTAR_PLANNER_H

#include <ros/ros.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/costmap_2d.h>
#include <nav_core/base_global_planner.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <vector>
#include <queue>
#include <set>
#include <cmath>

#define infinity 1.0e10

namespace astar_planner {

struct Node {
    float cost;
    int index;
    bool operator<(const Node& other) const {
        return cost < other.cost;
    }
};

class AstarPlanner : public nav_core::BaseGlobalPlanner {
public:
    AstarPlanner();
    AstarPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);
    void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros);
    bool makePlan(const geometry_msgs::PoseStamped& start, 
                  const geometry_msgs::PoseStamped& goal, 
                  std::vector<geometry_msgs::PoseStamped>& plan);

private:
    int width;
    int height;
    int map_size;
    std::vector<bool> OGM;

    ros::Publisher plan_pub_;
    std::string frame_id_;
    bool initialized_;
    costmap_2d::Costmap2DROS* costmap_ros_;
    costmap_2d::Costmap2D* costmap_;

    // Core A* functions
    std::vector<int> get_neighbors(int current_cell);
    double getMoveCost(int firstIndex, int secondIndex);
    double getHeuristic(int cell_index, int goal_index);
    bool isInBounds(int x, int y);
    void publishPlan(const std::vector<geometry_msgs::PoseStamped>& path);

    // Improved A* functions
    double getDistance(int idx1, int idx2);
    // bool isLineOfSightFree(int idx1, int idx2);
    bool isLineOfSightFree(int idx1, int idx2, int max_allowed_cost);
    std::vector<int> removeRedundantNodes(const std::vector<int>& path);
    std::vector<geometry_msgs::PoseStamped> smoothPathBSpline(const std::vector<int>& path, const geometry_msgs::PoseStamped& goal);
};

}; // namespace astar_planner

#endif // ASTAR_PLANNER_H