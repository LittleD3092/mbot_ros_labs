#include "frontier_explorer.hpp"
#include <queue>
#include <map>
#include <limits>
#include "rclcpp/rclcpp.hpp"

std::optional<geometry_msgs::msg::Pose2D> FrontierExplorer::selectGoal(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const ObstacleDistanceGrid &dist_grid)
{
    // Convert robot pose to grid coordinates
    int robot_gx = static_cast<int>((robot_pose.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
    int robot_gy = static_cast<int>((robot_pose.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());

    // Detect frontier cells
    auto raw_frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid);

    if (raw_frontiers.empty()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No frontiers found");
        return std::nullopt;
    }

    RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "Found %zu frontier points", raw_frontiers.size());

    // Cluster frontiers by distance
    auto clustered = clusterFrontiers(raw_frontiers);

    // Pick the closest frontier cluster
    double closest_distance = std::numeric_limits<double>::max();
    geometry_msgs::msg::Point best_frontier;

    for (const auto& centroid : clustered) {
        double dx = centroid.x - robot_pose.x;
        double dy = centroid.y - robot_pose.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        // Skip if too close to robot
        if (distance < min_frontier_distance) {
            continue;
        }

        if (distance < closest_distance) {
            closest_distance = distance;
            best_frontier = centroid;
        }
    }

    // Check if we found a valid frontier
    if (closest_distance == std::numeric_limits<double>::max()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No valid frontiers (all too close)");
        return std::nullopt;
    }

    // Calculate heading toward the frontier
    double dx = best_frontier.x - robot_pose.x;
    double dy = best_frontier.y - robot_pose.y;
    double approach_angle = std::atan2(dy, dx);

    geometry_msgs::msg::Pose2D goal;
    goal.x = best_frontier.x;
    goal.y = best_frontier.y;
    goal.theta = approach_angle;

    return goal;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::detectFrontiers(
    int robot_gx, int robot_gy,
    const ObstacleDistanceGrid &dist_grid)
{
    (void)robot_gx;
    (void)robot_gy;

    int width = dist_grid.getWidth();
    int height = dist_grid.getHeight();
    std::vector<geometry_msgs::msg::Point> frontier_points;

    // TODO: How would you define and find frontiers
    // use isFrontierCell()
    // Search radius around the robot (in grid cells)
    const int search_radius = 100;
    const int y_end = std::min(height, robot_gy + search_radius);
    const int x_end = std::min(width, robot_gx + search_radius);

    for (int y = std::max(0, robot_gy - search_radius); y < y_end; ++y) {
        for (int x = std::max(0, robot_gx - search_radius); x < x_end; ++x) {
            if (isFrontierCell(x, y, dist_grid)) {
                frontier_points.push_back(gridToWorld(x, y, dist_grid));
            }
        }
    }

    return frontier_points;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::clusterFrontiers(
    const std::vector<geometry_msgs::msg::Point> &frontiers)
{
    if (frontiers.empty()) return {};
    
    std::vector<geometry_msgs::msg::Point> centroids;

    // TODO: we cluster frontiers to centroids and return the vector
    // Distance threshold for grouping frontier points (meters)
    const double cluster_distance = 0.3;
    const double cluster_dist_sq = cluster_distance * cluster_distance;

    // Track which frontier points have already been clustered
    std::vector<bool> visited(frontiers.size(), false);

    for (size_t i = 0; i < frontiers.size(); ++i) {
        if (visited[i]) continue;

        // BFS to grow a cluster, accumulating the centroid sum as we go
        geometry_msgs::msg::Point centroid;
        size_t count = 0;
        std::queue<size_t> q;

        q.push(i);
        visited[i] = true;

        while (!q.empty()) {
            const size_t current = q.front();
            q.pop();

            centroid.x += frontiers[current].x;
            centroid.y += frontiers[current].y;
            ++count;

            for (size_t j = 0; j < frontiers.size(); ++j) {
                if (visited[j]) continue;

                const double dx = frontiers[current].x - frontiers[j].x;
                const double dy = frontiers[current].y - frontiers[j].y;

                if (dx * dx + dy * dy < cluster_dist_sq) {
                    visited[j] = true;
                    q.push(j);
                }
            }
        }

        centroid.x /= count;
        centroid.y /= count;
        centroids.push_back(centroid);
    }

    return centroids;
}

bool FrontierExplorer::isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid)
{
    // Must be in bounds
    if (!dist_grid.isCellInGrid(x, y)) {
        return false;
    }

    // Must be a free cell (occupancy < kFreeThreshold)
    const int8_t occ = dist_grid.getOccupancy(x, y);
    if (occ < 0 || occ >= kFreeThreshold) {
        return false;
    }

    // Must be adjacent to unknown cell (8-connectivity)
    const int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    for (int i = 0; i < 8; ++i) {
        int nx = x + dx[i];
        int ny = y + dy[i];
        if (dist_grid.isCellInGrid(nx, ny)) {
            if (dist_grid.getOccupancy(nx, ny) == -1) {
                return true;  // Adjacent to unknown
            }
        }
    }

    return false;
}

geometry_msgs::msg::Point FrontierExplorer::gridToWorld(
    int x, int y,
    const ObstacleDistanceGrid &dist_grid)
{
    geometry_msgs::msg::Point pt;
    pt.x = dist_grid.getOrigin().position.x + (x + 0.5) * dist_grid.getResolution();
    pt.y = dist_grid.getOrigin().position.y + (y + 0.5) * dist_grid.getResolution();
    pt.z = 0.0;
    return pt;
}
