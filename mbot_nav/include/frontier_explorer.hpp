#pragma once

#include <vector>
#include <optional>
#include <cmath>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include "obstacle_distance_grid.hpp"

class FrontierExplorer
{
public:
    FrontierExplorer() = default;

    std::optional<geometry_msgs::msg::Pose2D> selectGoal(
        const geometry_msgs::msg::Pose2D &robot_pose,
        const ObstacleDistanceGrid &dist_grid);

    // Check if a goal is reachable
    // - Used to check if a goal is still reachable after map updates in exploration
    bool isGoalReachable(
        const geometry_msgs::msg::Pose2D &robot_pose,
        const geometry_msgs::msg::Pose2D &goal,
        const ObstacleDistanceGrid &dist_grid);

    // Minimum distance (meters) from the robot to a goal.
    // - Make the explorer skip a goal if it's too close to the robot.
    // - Keep it above exploration_node's goal_reached_threshold_ (0.15). Otherwise, the explorer may pick a goal that is too close, and navigation will skip it, causing a loop of picking the same goal and navigation reporting reached.
    double min_frontier_distance = 0.2;

    // Clearance (meters) required around robot positions from obstacles.
    // - Must match kMinClearance in astar_planner.hpp (0.13), so every goal we pick is one A* can plan to.
    double robot_clearance = 0.13;

    // The distance (meters) stepped back from a frontier cell to the goal point.
    // - Used to determine the goal point corresponding to a frontier cell.
    double goal_step_back = 0.2;

    // Distance (meters) for clustering nearby frontiers
    double max_cluster_link_distance = 0.15;

private:
    // Occupancy (0-100) below which a known cell counts as free
    static constexpr int8_t kFreeThreshold = 25;

    // Detects reachable frontier cells and returns their world coordinates.
    // - goal_points: The corresponding stepped-back goal points for each frontier cell.
    std::vector<geometry_msgs::msg::Point> detectFrontiers(
        int robot_gx, int robot_gy,
        const ObstacleDistanceGrid &dist_grid,
        std::vector<geometry_msgs::msg::Point> &goal_points);

    // Clusters frontier points by distance threshold, returns centroids
    std::vector<geometry_msgs::msg::Point> clusterFrontiers(
        const std::vector<geometry_msgs::msg::Point> &frontiers);

    bool isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid);

    // Check if the cell is free and has enough distance from obstacles
    bool isDrivable(int x, int y, const ObstacleDistanceGrid &dist_grid);

    // Snap the (x, y) start cell to a nearby drivable cell within start_snap_radius.
    bool snapStartCell(int &x, int &y, const ObstacleDistanceGrid &dist_grid);

    // Meters; must match snap_radius_ in astar_planner.hpp
    static constexpr double start_snap_radius = 0.1;

    geometry_msgs::msg::Point gridToWorld(
        int x, int y,
        const ObstacleDistanceGrid &dist_grid);
};
