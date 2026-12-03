#pragma once

#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "obstacle_distance_grid.hpp"

#include <vector>
#include <unordered_map>
#include <queue>

struct AStarNode {
    int x, y;         // grid coordinates
    float cost;       // g-cost - cost to get here from the start.
    float priority;   // f-cost = g-cost + h-cost
    bool operator>(const AStarNode& other) const {
        return priority > other.priority;
    }
};

class AStarPlanner {
public:
    AStarPlanner() = default;

    bool planPath(const ObstacleDistanceGrid& dist_grid,
                  const geometry_msgs::msg::Pose2D& start,
                  const geometry_msgs::msg::Pose2D& goal,
                  mbot_interfaces::msg::Pose2DArray& path,
                  float min_clearance = kMinClearance);

private:
    // Minimum distance (m) from walls for any cell on a path. Robot radius is 0.10 m.
    // Was 0.15: the corridors are ~0.48 m, so that left only an 18 cm wide lane, and SLAM's
    // walls are often drawn ~5 cm too close, which cut the map in half (robot couldn't get
    // home). The obstacle cost in planPath still keeps paths centered where there is room.
    // frontier_explorer.hpp robot_clearance must match.
    static constexpr float kMinClearance = 0.13f;

    // Clearance used by the current planPath call (its min_clearance argument)
    float min_clearance_ = kMinClearance;
    // smoothPath prefers shortcuts with this much more clearance (m), see there
    static constexpr float kCornerMargin = 0.04f;

    // True if A* may step into this cell: known, free and at least min_clearance_ from walls
    bool isCellFree(const ObstacleDistanceGrid& dist_grid, int x, int y) const;

    // Snap the (x, y) cell to a nearby drivable cell within snap_radius_.
    // Used for the start (robot inside the wall band after a SLAM correction)
    // and the goal (e.g. the origin drifting into the band on SLAM's map).
    bool snapToFreeCell(const ObstacleDistanceGrid& dist_grid, int& x, int& y) const;

    float snap_radius_ = 0.1f;  // meters

    float heuristic(int x1, int y1, int x2, int y2);

    std::vector<std::pair<int, int>> backtraceWaypoints(
        const std::unordered_map<int, int>& came_from, int goal_idx, int width);

    mbot_interfaces::msg::Pose2DArray smoothPath(
        const ObstacleDistanceGrid& dist_grid,
        const mbot_interfaces::msg::Pose2DArray& raw_path);

    // True if every point of the line is at least `clearance` from walls
    bool isLineFree(const ObstacleDistanceGrid& dist_grid,
                    float x0, float y0,
                    float x1, float y1,
                    float clearance);

    int toIndex(int x, int y, int width) const { return y * width + x; }

    float inflation_radius_ = 0.2f;  // obstacle buffer distance
};
