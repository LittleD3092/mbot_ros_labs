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
    std::vector<geometry_msgs::msg::Point> goal_points;
    auto raw_frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid, goal_points);
    if (raw_frontiers.empty()) {   // narrow passages: as navigation_node, try less clearance
        const double normal = robot_clearance;
        robot_clearance = fallback_clearance;
        raw_frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid, goal_points);
        robot_clearance = normal;
    }

    if (raw_frontiers.empty()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No frontiers found");
        return std::nullopt;
    }

    RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "Found %zu frontier points", raw_frontiers.size());

    // Cluster frontiers by distance
    auto clustered = clusterFrontiers(raw_frontiers);

    // For each cluster, turn its centroid into a goal and keep the closest goal.
    double closest_distance = std::numeric_limits<double>::max();
    geometry_msgs::msg::Point best_frontier;
    geometry_msgs::msg::Point best_goal;
    for (const auto& centroid : clustered) {
        // A centroid can land on a wall or in unknown space.
        // Use the closest point in the cluster as snapped frontier.
        size_t snap_idx = 0;
        double best_snap = std::numeric_limits<double>::max();
        for (size_t i = 0; i < raw_frontiers.size(); ++i) {
            const double d = std::hypot(raw_frontiers[i].x - centroid.x,
                                        raw_frontiers[i].y - centroid.y);
            if (d < best_snap) {
                best_snap = d;
                snap_idx = i;
            }
        }

        // Set the goal as the stepped-back point of the snapped frontier
        const auto& goal_point = goal_points[snap_idx];
        const double distance = std::hypot(goal_point.x - robot_pose.x,
                                           goal_point.y - robot_pose.y);

        // Skip if the goal is too close to the robot
        if (distance < min_frontier_distance) {
            continue;
        }

        if (distance < closest_distance) {
            closest_distance = distance;
            best_frontier = raw_frontiers[snap_idx];
            best_goal = goal_point;
        }
    }

    // Check if we found a valid frontier
    if (closest_distance == std::numeric_limits<double>::max()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No valid frontiers (all too close)");
        return std::nullopt;
    }

    // Calculate heading toward the frontier (from the goal, so the robot faces it)
    double dx = best_frontier.x - best_goal.x;
    double dy = best_frontier.y - best_goal.y;
    double approach_angle = std::atan2(dy, dx);

    geometry_msgs::msg::Pose2D goal;
    goal.x = best_goal.x;
    goal.y = best_goal.y;
    goal.theta = approach_angle;

    return goal;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::detectFrontiers(
    int robot_gx, int robot_gy,
    const ObstacleDistanceGrid &dist_grid,
    std::vector<geometry_msgs::msg::Point> &goal_points)
{
    goal_points.clear();
    int width = dist_grid.getWidth();
    int height = dist_grid.getHeight();
    std::vector<geometry_msgs::msg::Point> frontier_points;

    // Snap the robot's cell to a nearby drivable cell.
    // If the robot is in a wall, return empty frontier points.
    if (!snapStartCell(robot_gx, robot_gy, dist_grid)) {
        return frontier_points;
    }

    // Use BFS starting from the robot to find reachable frontier cells.
    // Filter out cells that are occupied or too close to obstacles.
    // This ensures gaps in the wall is not treated as a frontier.
    // visited: keep track of visited cells during BFS
    std::vector<bool> visited(width * height, false);
    // q: queue for BFS for next cells to explore
    std::queue<std::pair<int, int>> q;
    q.push({robot_gx, robot_gy});
    visited[robot_gy * width + robot_gx] = true;

    // parent: index of the cell each cell was reached from.
    // Used to step back from a frontier cell to get a safe goal point.
    std::vector<int> parent(width * height, -1);
    parent[robot_gy * width + robot_gx] = robot_gy * width + robot_gx;
    // step_back_cells: the number of cells to step back from a frontier cell to the safe goal point.
    const int step_back_cells =
        static_cast<int>(std::lround(goal_step_back / dist_grid.getResolution()));

    // Directions for 4-connectivity (up, down, left, right)
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};

    while (!q.empty()) {
        // Get the next cell from the queue
        auto [x, y] = q.front();
        q.pop();

        // Check each of the 4 connected neighbors
        for (int i = 0; i < 4; ++i) {
            // nx, ny: neighbor cell
            const int nx = x + dx[i];
            const int ny = y + dy[i];

            // Skip if out of bounds or already visited
            if (!dist_grid.isCellInGrid(nx, ny) || visited[ny * width + nx]) {
                continue;
            }

            // Skip if the neighbor cell is occupied or too close to an obstacle
            if (!isDrivable(nx, ny, dist_grid)) {
                continue;
            }

            // Mark this neighbor visited and add it to the queue to explore its neighbors
            // Also record the parent cell
            visited[ny * width + nx] = true;
            parent[ny * width + nx] = y * width + x;
            q.push({nx, ny});

            // If the neighbor is a frontier cell, add it to the list of frontier points
            if (isFrontierCell(nx, ny, dist_grid)) {
                frontier_points.push_back(gridToWorld(nx, ny, dist_grid));

                // Calculate the stepped-back goal for this frontier cell
                int idx = ny * width + nx;
                for (int s = 0; s < step_back_cells && parent[idx] != idx; ++s) {
                    idx = parent[idx];
                }
                goal_points.push_back(gridToWorld(idx % width, idx / width, dist_grid));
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

bool FrontierExplorer::isGoalReachable(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const geometry_msgs::msg::Pose2D &goal,
    const ObstacleDistanceGrid &dist_grid)
{
    if (pathLength(robot_pose, goal, dist_grid) >= 0.0) return true;
    // A goal picked with fallback_clearance stays reachable with it
    const double normal = robot_clearance;
    robot_clearance = fallback_clearance;
    const bool ok = pathLength(robot_pose, goal, dist_grid) >= 0.0;
    robot_clearance = normal;
    return ok;
}

std::vector<double> FrontierExplorer::pathLengths(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const ObstacleDistanceGrid &dist_grid)
{
    const double res = dist_grid.getResolution();
    const int width = dist_grid.getWidth();
    std::vector<double> out(width * dist_grid.getHeight(), -1.0);
    int x0 = static_cast<int>((robot_pose.x - dist_grid.getOrigin().position.x) / res);
    int y0 = static_cast<int>((robot_pose.y - dist_grid.getOrigin().position.y) / res);
    if (!snapStartCell(x0, y0, dist_grid)) return out;

    std::queue<std::pair<int, int>> q;
    q.push({x0, y0});
    out[y0 * width + x0] = 0.0;
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};
    while (!q.empty()) {
        auto [x, y] = q.front();
        q.pop();
        for (int i = 0; i < 4; ++i) {
            const int nx = x + dx[i];
            const int ny = y + dy[i];
            if (!dist_grid.isCellInGrid(nx, ny) || out[ny * width + nx] >= 0.0 ||
                !isDrivable(nx, ny, dist_grid)) {
                continue;
            }
            out[ny * width + nx] = out[y * width + x] + res;
            q.push({nx, ny});
        }
    }
    return out;
}

double FrontierExplorer::pathLength(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const geometry_msgs::msg::Pose2D &goal,
    const ObstacleDistanceGrid &dist_grid)
{
    const double res = dist_grid.getResolution();
    const double ox = dist_grid.getOrigin().position.x;
    const double oy = dist_grid.getOrigin().position.y;
    int robot_gx = static_cast<int>((robot_pose.x - ox) / res);
    int robot_gy = static_cast<int>((robot_pose.y - oy) / res);
    const int goal_gx = static_cast<int>((goal.x - ox) / res);
    const int goal_gy = static_cast<int>((goal.y - oy) / res);

    if (!snapStartCell(robot_gx, robot_gy, dist_grid) ||
        !isDrivable(goal_gx, goal_gy, dist_grid)) {
        return -1.0;
    }

    // Same BFS as detectFrontiers, stopping as soon as the goal's cell is reached
    const int width = dist_grid.getWidth();
    std::vector<int> steps(width * dist_grid.getHeight(), -1);   // -1 = not visited
    std::queue<std::pair<int, int>> q;
    q.push({robot_gx, robot_gy});
    steps[robot_gy * width + robot_gx] = 0;

    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};

    while (!q.empty()) {
        auto [x, y] = q.front();
        q.pop();
        if (x == goal_gx && y == goal_gy) {
            return steps[y * width + x] * res;
        }
        for (int i = 0; i < 4; ++i) {
            const int nx = x + dx[i];
            const int ny = y + dy[i];
            if (!dist_grid.isCellInGrid(nx, ny) || steps[ny * width + nx] >= 0 ||
                !isDrivable(nx, ny, dist_grid)) {
                continue;
            }
            steps[ny * width + nx] = steps[y * width + x] + 1;
            q.push({nx, ny});
        }
    }
    return -1.0;
}

bool FrontierExplorer::snapStartCell(int &x, int &y, const ObstacleDistanceGrid &dist_grid)
{
    if (isDrivable(x, y, dist_grid)) return true;

    const int r = static_cast<int>(std::ceil(start_snap_radius / dist_grid.getResolution()));
    int best_x = x, best_y = y;
    int best_d2 = std::numeric_limits<int>::max();
    for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
            const int d2 = dx * dx + dy * dy;
            if (d2 > r * r || d2 >= best_d2) continue;
            if (isDrivable(x + dx, y + dy, dist_grid)) {
                best_d2 = d2;
                best_x = x + dx;
                best_y = y + dy;
            }
        }
    }
    if (best_d2 == std::numeric_limits<int>::max()) return false;
    x = best_x;
    y = best_y;
    return true;
}

bool FrontierExplorer::isDrivable(int x, int y, const ObstacleDistanceGrid &dist_grid)
{
    if (!dist_grid.isCellInGrid(x, y)) {
        return false;
    }
    const int8_t occ = dist_grid.getOccupancy(x, y);
    return occ >= 0 && occ < kFreeThreshold &&
           dist_grid.getDistance(x, y) >= robot_clearance;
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
