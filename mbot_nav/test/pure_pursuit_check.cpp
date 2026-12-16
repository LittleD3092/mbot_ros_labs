// Self-check for PurePursuitController (no ROS needed). Build and run from the repo root in the container:
//   g++ -std=c++17 -Imbot_nav/include $(for d in /opt/ros/jazzy/include/*/; do printf -- "-I$d "; done) \
//       mbot_nav/test/pure_pursuit_check.cpp mbot_nav/src/controllers/pure_pursuit_controller.cpp \
//       mbot_nav/src/obstacle_distance_grid.cpp -o /tmp/pp && /tmp/pp
// 1) replays the arena 7 spin: robot stopped on segment A->B after cutting corner A.
// 3) near walls (short lookahead): a U-turn around the end of a wall stub on a path 0.115 m from it.
#include "controllers/pure_pursuit_controller.hpp"
#include <cassert>
#include <cstdio>
#include <algorithm>
#include <nav_msgs/msg/occupancy_grid.hpp>
geometry_msgs::msg::Pose2D P(double x, double y) { geometry_msgs::msg::Pose2D p; p.x = x; p.y = y; return p; }

// Wall stub through the occupied cells' centres (x 1.025, from y 0.225 up; in a SLAM map the
// surface is somewhere in the cell); robot radius 0.10. Drives the U-turn around its end
// and returns how close the robot's centre got to the stub (and whether it reached the goal).
double uturn(const ObstacleDistanceGrid* walls, bool& reached) {
    PurePursuitController c;
    c.walls = walls;
    // Path 0.115 m from the stub (cell centres x 1.025, lowest y 0.225), around its end
    c.setPlan({P(0.91, 0.11), P(1.14, 0.11), P(1.14, 1.0)}, 0.91, 1.0);
    double x = 0.91, y = 1.0, th = -M_PI / 2, closest = 1e9;
    for (int i = 0; i < 1200; ++i) {
        auto cmd = c.computeVelocityCommands(x, y, th);
        th += cmd.angular.z * 0.05; x += cmd.linear.x * std::cos(th) * 0.05; y += cmd.linear.x * std::sin(th) * 0.05;
        const double dx = std::fabs(x - 1.025), dy = std::max({0.225 - y, 0.0, y - 1.475});
        closest = std::min(closest, std::hypot(dx, dy));
    }
    reached = std::hypot(x - 1.14, y - 1.0) < 0.02;
    return closest;
}
int main() { setvbuf(stdout, nullptr, _IONBF, 0);
    // 1) the bag case: from where it stopped, it must drive to the goal, not spin
    PurePursuitController c;
    c.stop_at_corners = true;   // Event 2 (the skip rule that fixes this is Event 2 only)
    c.setPlan({P(-0.84, -0.66), P(-0.90, -0.42), P(-0.92, -0.40)}, -1.70, -0.48);
    double x = -0.866, y = -0.560, th = 0.6;
    for (int i = 0; i < 400; ++i) {
        auto cmd = c.computeVelocityCommands(x, y, th);
        x += cmd.linear.x * std::cos(th) * 0.05; y += cmd.linear.x * std::sin(th) * 0.05; th += cmd.angular.z * 0.05;
    }
    std::printf("bag case: end (%.3f, %.3f), %.1f cm from goal\n", x, y, 100 * std::hypot(x + 0.92, y + 0.40));
    assert(std::hypot(x + 0.92, y + 0.40) < 0.02);
    // 2) a normal square route still tracks its corners (max distance from the path)
    PurePursuitController d;
    d.setPlan({P(1, 0), P(1, 1), P(0, 1), P(0, 0)}, 0, 0);
    x = 0; y = 0; th = 0; double worst = 0, farthest = 0;
    for (int i = 0; i < 2000; ++i) {
        auto cmd = d.computeVelocityCommands(x, y, th);
        x += cmd.linear.x * std::cos(th) * 0.05; y += cmd.linear.x * std::sin(th) * 0.05; th += cmd.angular.z * 0.05;
        worst = std::max(worst, std::min({std::fabs(y), std::fabs(x - 1), std::fabs(y - 1), std::fabs(x)}));
        farthest = std::max(farthest, std::hypot(x, y));
    }
    std::printf("square: end (%.3f, %.3f), worst off-path %.1f cm\n", x, y, 100 * worst);
    // It ends where it starts (like Event 1's lap): it must still drive the lap.
    // 3.0 cm off at the corners is the committed (Event 1) controller's own figure.
    assert(std::hypot(x, y) < 0.02 && worst < 0.031 && farthest > 1.3);
    // 2a) Event 1 at 0.3 m/s (bag 2026-12-15 04:27): corner (1.22, 0) cut by 1 mm, so never "passed".
    // It stalled 15 cm further on, turning back; it must drive straight on
    {
        PurePursuitController e;
        e.linear_speed = 0.3;
        e.angular_speed_limit = 1.2;
        e.setPlan({P(1.22, 0), P(1.83, 0), P(1.83, 1.22)}, 1.22, 0.61);
        double x = 1.219, y = 0.001, th = -0.07, slowest = 1e9;
        while (x < 1.6) {
            auto cmd = e.computeVelocityCommands(x, y, th);
            slowest = std::min(slowest, cmd.linear.x);
            assert(slowest > 0.2);
            y = 0.001;                                  // stays the millimetre short, as the robot did
            x += cmd.linear.x * std::cos(th) * 0.05;
            th += cmd.angular.z * 0.05;
        }
        std::printf("corner cut by 1 mm: slowest %.2f m/s after it\n", slowest);
    }
    // 2b) a heading goal at the robot's position (360-degree inspection): one-way turn, no driving
    {
        PurePursuitController t;
        auto g = P(0.012, -0.008);
        g.theta = M_PI / 2;
        t.setPlan({g}, 0.0, 0.0);
        double th = 0.0;
        for (int i = 0; i < 200; ++i) {
            auto cmd = t.computeVelocityCommands(0.0, 0.0, th);
            assert(cmd.linear.x == 0.0 && cmd.angular.z >= 0.0);  // never drives, never turns back
            th += cmd.angular.z * 0.05;
        }
        std::printf("turn on the spot: heading %.1f deg (goal 90)\n", th * 180 / M_PI);
        assert(std::fabs(th - M_PI / 2) < 0.06);
    }
    // 2c) arena 7's 65 deg corner: (1.86,0.44) -> (1.92,0.28) -> (1.16,-0.48). With
    // stop_at_corners the robot faces the outgoing segment (-135 deg) within 5 cm of it;
    // without, it curves through (it was at -106 deg there and hit an unseen box)
    for (bool stop : {false, true}) {
        PurePursuitController k;
        k.stop_at_corners = stop;
        // normal lookahead (0.15): box 5/6 is invisible to the lidar, so no wall was near
        k.setPlan({P(1.92, 0.28), P(1.16, -0.48)}, 1.86, 0.44);
        double x = 1.86, y = 0.44, th = std::atan2(-0.16, 0.06), heading_out = 999, drove_off = 0;
        for (int i = 0; i < 400 && heading_out == 999; ++i) {
            auto cmd = k.computeVelocityCommands(x, y, th);
            // driving forward past the corner while still > 30 deg off the segment
            if (((x - 1.92) * -0.707 + (y - 0.28) * -0.707) > 0 && std::fabs(wrapToPi(th + 3 * M_PI / 4)) > M_PI / 6)
                drove_off += cmd.linear.x * 0.05;
            th += cmd.angular.z * 0.05; x += cmd.linear.x * std::cos(th) * 0.05; y += cmd.linear.x * std::sin(th) * 0.05;
            if (((x - 1.92) * -0.707 + (y - 0.28) * -0.707) > 0.05) heading_out = th * 180 / M_PI;  // 5 cm along it
        }
        std::printf("65 deg corner, stop_at_corners %d: heading 5 cm past it %.0f deg (segment -135), "
                    "driven while > 30 deg off %.1f cm\n", stop, heading_out, 100 * drove_off);
        if (stop) assert(std::fabs(heading_out + 135) < 12);
        if (stop) assert(drove_off < 0.01);
    }
    // 2d) corner_decel (Event 3): slow at the corner, not full speed to a dead stop (a crate slid off the fork)
    for (double decel : {0.0, 0.2}) {
        PurePursuitController k;
        k.stop_at_corners = true;
        k.corner_decel = decel;
        k.setPlan({P(1, 0), P(1, 1)}, 0, 0);
        double x = 0, y = 0, th = 0, v = 0, drop = 0, t = 0;
        for (; std::hypot(x - 1, y - 1) > 0.02 && t < 60; t += 0.05) {
            auto cmd = k.computeVelocityCommands(x, y, th);
            if (y < 0.5) drop = std::max(drop, v - cmd.linear.x);      // not the goal
            v = cmd.linear.x;
            th += cmd.angular.z * 0.05; x += v * std::cos(th) * 0.05; y += v * std::sin(th) * 0.05;
        }
        std::printf("90 deg corner, corner_decel %.1f: largest drop in speed %.2f m/s, %.1f s in all\n", decel, drop, t);
        assert(t < 60 && (decel == 0.0 || drop < 0.08));
    }
    // 3) near walls
    nav_msgs::msg::OccupancyGrid m;
    m.info.resolution = 0.05; m.info.width = 40; m.info.height = 40;
    m.info.origin.position.x = 0.0; m.info.origin.position.y = 0.0;
    m.data.assign(40 * 40, 0);
    for (int r = 4; r < 30; ++r) m.data[r * 40 + 20] = 100;   // x 1.00..1.05, y 0.20..1.50
    ObstacleDistanceGrid grid;
    grid.computeDistFromMap(m);
    bool reached_plain, reached_checked;
    const double plain = uturn(nullptr, reached_plain), checked = uturn(&grid, reached_checked);
    std::printf("U-turn round a wall end: closest %.1f cm with the normal lookahead, %.1f cm with the wall map (robot radius 10 cm); goal reached %d / %d\n",
                100 * plain, 100 * checked, reached_plain, reached_checked);
    assert(reached_checked && checked > 0.11);  // no corner cut: stays at the path's clearance
    std::puts("pure pursuit self-check OK");
}
