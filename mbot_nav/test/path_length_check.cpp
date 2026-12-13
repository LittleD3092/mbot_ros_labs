// Self-check for FrontierExplorer::pathLength (wall viewpoints are ordered by it).
//   g++ -std=c++17 -Imbot_nav/include $(for d in /opt/ros/jazzy/include/*/; do printf -- "-I$d "; done) \
//     mbot_nav/test/path_length_check.cpp mbot_nav/src/frontier_explorer.cpp mbot_nav/src/obstacle_distance_grid.cpp \
//     -L/opt/ros/jazzy/lib -lrclcpp -lrcutils -o /tmp/pl && (source /opt/ros/jazzy/setup.bash; /tmp/pl)
#include <cassert>
#include <cmath>
#include <cstdio>
#include "frontier_explorer.hpp"
#include "obstacle_distance_grid.hpp"

int main()
{
    // 2 m x 2 m free at 0.02 m; a wall x = 1.0 from y = 0 up to y = 1.4 (gap above it)
    nav_msgs::msg::OccupancyGrid m;
    m.info.resolution = 0.02;
    m.info.width = m.info.height = 100;
    m.data.assign(100 * 100, 0);
    for (int y = 0; y < 70; ++y) m.data[y * 100 + 50] = 100;
    for (int i = 0; i < 100; ++i) {   // border walls
        m.data[i] = m.data[99 * 100 + i] = m.data[i * 100] = m.data[i * 100 + 99] = 100;
    }
    ObstacleDistanceGrid g;
    g.computeDistFromMap(m);
    FrontierExplorer fe;
    geometry_msgs::msg::Pose2D a, b, c;
    a.x = 0.6; a.y = 0.4;
    b.x = 1.4; b.y = 0.4;     // 0.8 m away in a straight line, but behind the wall
    c.x = 0.6; c.y = 1.0;     // same side: 0.6 m
    const double ab = fe.pathLength(a, b, g), ac = fe.pathLength(a, c, g);
    std::printf("behind the wall: %.2f m (straight 0.80), same side: %.2f m (straight 0.60)\n", ab, ac);
    assert(ab > 2.0);                       // up past y = 1.4 + clearance and back down
    assert(std::fabs(ac - 0.60) < 0.03);
    geometry_msgs::msg::Pose2D w; w.x = 1.0; w.y = 0.4;   // on the wall
    assert(fe.pathLength(a, w, g) < 0.0 && !fe.isGoalReachable(a, w, g));
    assert(fe.isGoalReachable(a, b, g));
    const auto all = fe.pathLengths(a, g);   // one search: the same answers
    auto at = [&](const geometry_msgs::msg::Pose2D& p) { return all[int(p.y / 0.02) * 100 + int(p.x / 0.02)]; };
    assert(std::fabs(at(b) - ab) < 1e-9 && std::fabs(at(c) - ac) < 1e-9 && at(w) < 0.0);
    // A wall x = 1.0 with one 0.24 m gap: too narrow at 0.13 (needs 0.26), fine at 0.11 (0.22)
    nav_msgs::msg::OccupancyGrid m2 = m;
    for (int y = 0; y < 100; ++y) m2.data[y * 100 + 50] = (y >= 44 && y < 56) ? 0 : 100;
    ObstacleDistanceGrid g2;
    g2.computeDistFromMap(m2);
    assert(fe.pathLength(a, b, g2) < 0.0);          // not at 0.13
    assert(fe.isGoalReachable(a, b, g2));           // but with the fallback
    assert(fe.robot_clearance == 0.13);             // and the normal clearance is restored
    std::puts("narrow gap: reachable only with the fallback clearance");
    std::puts("path length check: PASS");
}
