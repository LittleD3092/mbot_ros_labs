// Self-check for navigation_node's isPathFree: a path just planned with the fallback clearance must not
// count as blocked. A* only checks cell centres; its diagonal steps pass corner cells closer to a wall
// than that (down to 0.10 m for 0.11). With the plain 0.11 limit such a path was replanned forever and
// the robot stood still (sim, Event 3 layout 4), so the limit is now what the path had when planned.
// Build and run like astar_fallback_check.cpp.
#include "planners/astar_planner.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

int main() {
    constexpr double kLeast = 0.0995;        // navigation_node's kLeastClearance
    std::mt19937 rng(1);
    int planned = 0, tight = 0;
    double lowest = 1.0;
    for (int map = 0; map < 4000; ++map) {
        // 1.6 m square room full of posts: narrow, slanted passages
        nav_msgs::msg::OccupancyGrid m;
        m.info.resolution = 0.02; m.info.width = m.info.height = 80;
        m.data.assign(80 * 80, 0);
        for (int i = 0; i < 80; ++i) m.data[i] = m.data[79 * 80 + i] = m.data[i * 80] = m.data[i * 80 + 79] = 100;
        for (int k = 0; k < 14; ++k) {
            const int x = 2 + rng() % 74, y = 2 + rng() % 74;
            for (int a = 0; a < 4; ++a) for (int b = 0; b < 4; ++b) m.data[(y + a) * 80 + x + b] = 100;
        }
        ObstacleDistanceGrid g;
        g.computeDistFromMap(m);
        AStarPlanner a;
        geometry_msgs::msg::Pose2D s, e;
        s.x = s.y = 0.25; e.x = e.y = 1.35;
        mbot_interfaces::msg::Pose2DArray path;
        if (a.planPath(g, s, e, path) || !a.planPath(g, s, e, path, 0.11f)) continue;
        ++planned;
        double least = 1.0;
        for (size_t i = 1; i + 1 < path.poses.size(); ++i) {   // [0]: the robot's own cell
            const auto &p = path.poses[i], &q = path.poses[i + 1];
            const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(q.x - p.x, q.y - p.y) / 0.01)));
            for (int k = 0; k <= n; ++k)
                least = std::min<double>(least, g.getDistance(static_cast<int>((p.x + (q.x - p.x) * k / n) / 0.02),
                                                              static_cast<int>((p.y + (q.y - p.y) * k / n) / 0.02)));
        }
        tight += least < 0.11;
        lowest = std::min(lowest, least);
    }
    std::printf("%d fallback paths: %d below 0.11 m when planned, lowest %.4f m\n", planned, tight, lowest);
    const bool ok = tight > 0 && lowest >= kLeast;
    std::puts(ok ? "replan loop check: PASS" : "replan loop check: FAIL");
    return ok ? 0 : 1;
}
