#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <vector>
#include <cmath>
#include "utils.hpp"
#include "obstacle_distance_grid.hpp"

// Pure Pursuit controller — geometric path tracker.
// Call computeVelocityCommands() at ~20 Hz. All waypoints are in the world frame.
class PurePursuitController
{
public:
    PurePursuitController() = default;

    // Load the full path. Unlike RTR, Pure Pursuit needs the entire path at once.
    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                 double current_x, double current_y);

    // Compute and return cmd_vel toward the lookahead point on the path.
    // Returns zero twist when there is no active plan.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta);

    // Tunable parameters
    // How far ahead along the path to steer toward. Pure pursuit cuts corners by a part of
    // this, and the maze leaves only ~3 cm between the robot and the walls on a planned path
    // (planner clearance 0.13 m, robot radius ~0.10 m), so keep it short.
    double lookahead_distance  = 0.15;  // meters (was 0.3)
    double linear_speed        = 0.2;   // m/s — max forward speed, same as RTR (was 0.15)
    // Same turn rate limit as RTR: SLAM was tuned for it (it skips mapping fast-turning scans)
    double angular_speed_limit = M_PI / 4.0;  // rad/s (was 1.0)
    double goal_threshold      = 0.015; // meters — position tolerance for final goal (Level 1 return: 200 pts < 3 cm)
    double turn_only_distance  = 0.05;  // m: a goal closer than this only turns to its heading (setPlan)
    double heading_threshold   = 0.05;  // rad   — heading tolerance for final goal
    double angular_gain        = 2.0;   // P gain for turning in place (final heading, sharp turns)
    // Slowest final-heading turn: below about this the real wheels stay in static friction and
    // the robot never reaches heading_threshold (value from another team; check on our robot).
    double min_angular_speed   = 0.3;   // rad/s
    // If the lookahead point is more than turn_in_place_angle off the robot's heading (start
    // of a path, a sharp corner, turning around in a dead end), turn in place until it's within
    // drive_again_angle, instead of driving the turn as an arc. In the sim, starting to drive
    // at 60 deg swept the robot into the side wall when turning around in a dead end.
    double turn_in_place_angle = M_PI / 6.0;   // rad (30 deg)
    double drive_again_angle   = M_PI / 18.0;  // rad (10 deg)

    // Wall map (the planner's: walls and tag boxes). Within near_wall of a wall the controller
    // uses near_wall_lookahead. The planner checks the path only, at 0.11 m clearance in the
    // fallback (robot radius 0.10), and pure pursuit cut corners by 1-3 cm: that clipped wall
    // ends in the sim (Event 2 wall checks). nullptr: always the normal lookahead.
    const ObstacleDistanceGrid* walls = nullptr;
    double near_wall           = 0.15;  // m, robot centre to the nearest occupied cell centre
    double near_wall_lookahead = 0.06;  // m

    // At a path corner sharper than turn_in_place_angle, drive to it and turn in place to face
    // the next segment before driving it, so the camera sees it first (the lidar can't see
    // Event 2's tag boxes). Without this the robot drove a 65 deg corner as an arc and hit an
    // unseen box just past it (sim arena 7). Off for Event 1's speed run.
    bool stop_at_corners = false;
    double corner_passed = 0.05;  // m along the next segment: a corner the robot cut is behind it
    // m/s^2: brake this gently for those corners, so a carried crate doesn't slide off the fork.
    // 0: full speed up to the corner, then stop dead.
    double corner_decel = 0.0;

private:
    std::vector<geometry_msgs::msg::Pose2D> path_;  // waypoints not passed yet
    // Start of the current path segment (seg_start_ -> path_[0]): the robot's position
    // when the plan was set, then each waypoint the robot has passed.
    geometry_msgs::msg::Pose2D seg_start_;
    // True once the final goal's position is reached: only the final turn is left. Latched
    // so pose jitter around goal_threshold doesn't switch back to driving (like RTR's STATE 3).
    bool at_goal_ = false;
    // True while turning in place toward the lookahead point (see turn_in_place_angle)
    bool turning_in_place_ = false;

    geometry_msgs::msg::Twist pursue(double x, double y, double theta);  // pure pursuit, no check
    double clearanceAt(double x, double y) const;
    static bool isSharp(const geometry_msgs::msg::Pose2D& before, const geometry_msgs::msg::Pose2D& at,
                        const geometry_msgs::msg::Pose2D& after, double angle);
    double distanceToCorner(double x, double y) const;  // m along the path to the next sharp one; infinity: none

    // Find the lookahead point; pops passed waypoints from path_.
    // Returns false if there is no path.
    bool findLookaheadPoint(double x, double y, double& lx, double& ly);
};
