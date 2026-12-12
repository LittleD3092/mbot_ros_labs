#include "controllers/pure_pursuit_controller.hpp"
#include <algorithm>
#include <cmath>

void PurePursuitController::setPlan(
    const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
    double current_x, double current_y)
{
    path_ = waypoints;
    // The first segment starts where the robot is now
    seg_start_.x = current_x;
    seg_start_.y = current_y;
    at_goal_ = false;
    turning_in_place_ = false;
}

geometry_msgs::msg::Twist PurePursuitController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    if (path_.empty()) return cmd;

    const auto& goal = path_.back();
    const double goal_dist = std::hypot(goal.x - x, goal.y - y);

    // Final goal reached: stop there, then turn in place to its heading
    if (at_goal_ || (path_.size() == 1 && goal_dist < goal_threshold)) {
        at_goal_ = true;
        const double heading_error = wrapToPi(goal.theta - theta);
        if (std::fabs(heading_error) < heading_threshold) {
            path_.clear();  // done
            at_goal_ = false;
            return cmd;
        }
        cmd.angular.z = std::clamp(angular_gain * heading_error, -angular_speed_limit, angular_speed_limit);
        if (std::fabs(cmd.angular.z) < min_angular_speed) cmd.angular.z = std::copysign(min_angular_speed, heading_error);
        return cmd;
    }

    double lx, ly;
    if (!findLookaheadPoint(x, y, lx, ly)) return cmd;

    // alpha: angle from the robot's heading to the lookahead point
    const double alpha = wrapToPi(std::atan2(ly - y, lx - x) - theta);

    // Lookahead point far to the side or behind: turn in place until roughly facing it
    if (std::fabs(alpha) > turn_in_place_angle) {
        turning_in_place_ = true;
    } else if (std::fabs(alpha) < drive_again_angle) {
        turning_in_place_ = false;
    }
    if (turning_in_place_) {
        cmd.angular.z = std::clamp(angular_gain * alpha, -angular_speed_limit, angular_speed_limit);
        return cmd;
    }

    // Pure pursuit: the arc through the robot (tangent to its heading) and the lookahead
    // point has curvature 2 sin(alpha) / distance.
    const double ld = std::max(std::hypot(lx - x, ly - y), 1e-3);
    const double curvature = 2.0 * std::sin(alpha) / ld;

    // Slower when not facing the path, and slow down for the final goal (1 m/s per m left)
    double v = linear_speed * std::cos(alpha);
    v = std::min(v, std::max(0.05, goal_dist));
    double w = v * curvature;

    // If that turns faster than the limit, slow down instead, so the robot stays on the
    // same arc (just clamping w would make it drive a wider arc than planned).
    if (std::fabs(w) > angular_speed_limit) {
        v *= angular_speed_limit / std::fabs(w);
        w = std::copysign(angular_speed_limit, w);
    }

    cmd.linear.x = v;
    cmd.angular.z = w;
    return cmd;
}

bool PurePursuitController::findLookaheadPoint(
    double x, double y, double& target_x, double& target_y)
{
    if (path_.empty()) return false;

    // Robot's position along the current segment seg_start_ -> path_[0]:
    // t = 0 at its start, t = 1 at its end (projection of the robot onto the segment)
    auto segmentT = [&](const geometry_msgs::msg::Pose2D& a, const geometry_msgs::msg::Pose2D& b) {
        const double sx = b.x - a.x, sy = b.y - a.y;
        const double len2 = sx * sx + sy * sy;
        return len2 > 0.0 ? ((x - a.x) * sx + (y - a.y) * sy) / len2 : 1.0;
    };

    // Pop waypoints the robot has passed (it's beyond the end of their segment).
    // The last waypoint is never popped: the goal check in computeVelocityCommands handles it.
    while (path_.size() > 1 && segmentT(seg_start_, path_[0]) >= 1.0) {
        seg_start_ = path_[0];
        path_.erase(path_.begin());
    }

    // Closest point on the current segment
    const double t = std::clamp(segmentT(seg_start_, path_[0]), 0.0, 1.0);
    double ax = seg_start_.x + t * (path_[0].x - seg_start_.x);
    double ay = seg_start_.y + t * (path_[0].y - seg_start_.y);

    // Walk lookahead_distance along the path from there. Measured along the path (not as a
    // circle around the robot), so at a corner the point goes around it, which keeps the
    // corner cutting small.
    double remaining = lookahead_distance;
    for (const auto& p : path_) {
        const double seg = std::hypot(p.x - ax, p.y - ay);
        if (seg >= remaining) {
            target_x = ax + (p.x - ax) * remaining / seg;
            target_y = ay + (p.y - ay) * remaining / seg;
            return true;
        }
        remaining -= seg;
        ax = p.x;
        ay = p.y;
    }

    // Less than lookahead_distance of path left: steer to the goal
    target_x = path_.back().x;
    target_y = path_.back().y;
    return true;
}
