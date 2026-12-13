// Self-check: with the fallback clearance (one narrow gap on the route), A*'s smoothed path still
// keeps the normal margin (kMinClearance + kCornerMargin = 0.17 m) away from the gap, and comes
// never closer than the fallback clearance in the gap. (On the sim arena 3 map, replanning the gap
// that was bumped gave 0.120 m true clearance against 0.100 m before.)
// Build and run from the repo root in the container:
//   g++ -std=c++17 -Imbot_nav/include -I/opt/mbot_deps/install/mbot_interfaces/include/mbot_interfaces \
//       $(for d in /opt/ros/jazzy/include/*/; do printf -- "-I$d "; done) mbot_nav/test/astar_fallback_check.cpp \
//       mbot_nav/src/planners/astar_planner.cpp mbot_nav/src/obstacle_distance_grid.cpp \
//       -L/opt/ros/jazzy/lib -lrclcpp -lrcutils -o /tmp/af && (source /opt/ros/jazzy/setup.bash; /tmp/af)
#include "planners/astar_planner.hpp"
#include <cassert>
#include <cstdio>
#include <algorithm>
#include <cmath>
int main() { setvbuf(stdout, nullptr, _IONBF, 0);
    // 3 m x 1.2 m corridor (walls: rows y = 0 and y = 1.18, columns x = 0 and 2.98), 2 cm cells;
    // a wall x = 2.0 across it with a 0.24 m gap at y 0.48..0.72 (too narrow for 0.13 each side),
    // and a stub x = 1.0 up to y 0.80 the route must go round (smoothing shortcuts hug its end)
    nav_msgs::msg::OccupancyGrid m;
    m.info.resolution = 0.02; m.info.width = 150; m.info.height = 60;
    m.data.assign(150 * 60, 0);
    auto wall = [&](int x, int y) { return y == 0 || y == 59 || x == 0 || x == 149 || (x == 100 && (y < 24 || y >= 36)) || (x == 50 && y < 40); };
    for (int y = 0; y < 60; ++y) for (int x = 0; x < 150; ++x) if (wall(x, y)) m.data[y * 150 + x] = 100;
    ObstacleDistanceGrid g;
    g.computeDistFromMap(m);
    AStarPlanner a;
    geometry_msgs::msg::Pose2D s, e;
    s.x = 0.3; s.y = 0.25; e.x = 2.7; e.y = 0.95;
    mbot_interfaces::msg::Pose2DArray path;
    assert(!a.planPath(g, s, e, path));         // not at 0.13
    assert(a.planPath(g, s, e, path, 0.11f));   // fallback
    // Closest approach of the path to a wall cell centre, away from the gap (x outside 1.8..2.2)
    double worst = 1e9, in_gap = 1e9;
    for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
        const auto &p = path.poses[i], &q = path.poses[i + 1];
        for (int k = 0; k <= 100; ++k) {
            const double x = p.x + (q.x - p.x) * k / 100, y = p.y + (q.y - p.y) * k / 100;
            if (std::fabs(x - 2.01) < 0.03) in_gap = std::min(in_gap, std::min(y - 0.47, 0.73 - y));  // gap: cell centres 0.47 / 0.73
            if (x > 1.8 && x < 2.2) continue;
            for (int wy = 0; wy < 60; ++wy) for (int wx = 0; wx < 150; ++wx)
                if (wall(wx, wy) && !(wx == 100 && std::fabs(x - 2.01) < 0.2))
                    worst = std::min(worst, std::hypot(x - (wx + 0.5) * 0.02, y - (wy + 0.5) * 0.02));
        }
    }
    std::printf("fallback path: %zu waypoints, closest to a wall away from the gap %.3f m, in the gap %.3f m (centre 0.13)\n",
                path.poses.size(), worst, in_gap);
    assert(worst >= 0.165 && in_gap >= 0.11);   // in the gap: within a 2 cm cell of the centre
    std::puts("astar fallback check: PASS");
}
