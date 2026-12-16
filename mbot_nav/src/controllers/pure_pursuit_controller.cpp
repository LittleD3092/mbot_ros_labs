#include "controllers/pure_pursuit_controller.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

void PurePursuitController::setPlan(
    const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
    double current_x, double current_y)
{
    path_ = waypoints;
    // The first segment starts where the robot is now
    seg_start_.x = current_x;
    seg_start_.y = current_y;
    // A plan that stays this close is a turn on the spot (mission_runner's 360-degree inspection:
    // four heading goals at the robot's position). Aiming at a point millimetres away first swung
    // the robot one way, then back the other. Every waypoint, not just the last: Event 1's lap
    // ends where it starts.
    at_goal_ = !waypoints.empty() &&
               std::all_of(waypoints.begin(), waypoints.end(), [&](const auto& w) {
                   return std::hypot(w.x - current_x, w.y - current_y) < turn_only_distance; });
    turning_in_place_ = false;
}

geometry_msgs::msg::Twist PurePursuitController::computeVelocityCommands(double x, double y, double theta)
{
    // Near a wall, track the path tightly: a short lookahead cuts corners less, and at a
    // corner the lookahead point swings past turn_in_place_angle, so the robot turns in place
    // at the waypoint and drives the straight segments the planner checked.
    if (!walls || clearanceAt(x, y) >= near_wall) return pursue(x, y, theta);
    const double saved = lookahead_distance;
    lookahead_distance = std::min(saved, near_wall_lookahead);
    geometry_msgs::msg::Twist cmd = pursue(x, y, theta);
    lookahead_distance = saved;
    return cmd;
}

double PurePursuitController::clearanceAt(double x, double y) const
{
    // Distance to the nearest occupied cell centre (the planner's convention), searched within
    // kReach. Not the distance grid's cell value: that comes in 5 cm steps (0.10, 0.11, 0.15
    // m...), too coarse to see the robot closing in on a wall by a centimetre.
    const double kReach = 0.2;
    const double res = walls->getResolution();
    const auto o = walls->getOrigin().position;
    const int cx = static_cast<int>(std::floor((x - o.x) / res));
    const int cy = static_cast<int>(std::floor((y - o.y) / res));
    const int k = static_cast<int>(std::ceil(kReach / res));
    double best = kReach;
    for (int gy = cy - k; gy <= cy + k; ++gy) {
        for (int gx = cx - k; gx <= cx + k; ++gx) {
            if (walls->isCellInGrid(gx, gy) && walls->getOccupancy(gx, gy) >= 50) {
                best = std::min(best, std::hypot(o.x + (gx + 0.5) * res - x, o.y + (gy + 0.5) * res - y));
            }
        }
    }
    return best;
}

geometry_msgs::msg::Twist PurePursuitController::pursue(double x, double y, double theta)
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
    // A corner counts as reached 2 cm short (findLookaheadPoint)
    if (stop_at_corners && corner_decel > 0.0)
        v = std::min(v, std::max(0.05, std::sqrt(2.0 * corner_decel * std::max(0.0, distanceToCorner(x, y) - 0.02))));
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

bool PurePursuitController::isSharp(const geometry_msgs::msg::Pose2D& before, const geometry_msgs::msg::Pose2D& at,
                                    const geometry_msgs::msg::Pose2D& after, double angle)
{
    return std::hypot(at.x - before.x, at.y - before.y) >= 0.01 && std::hypot(after.x - at.x, after.y - at.y) >= 0.01 &&
           std::fabs(wrapToPi(std::atan2(after.y - at.y, after.x - at.x) -
                              std::atan2(at.y - before.y, at.x - before.x))) > angle;
}

double PurePursuitController::distanceToCorner(double x, double y) const
{
    double dist = 0.0;
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
        dist += i ? std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y)
                  : std::hypot(path_[0].x - x, path_[0].y - y);
        if (isSharp(i ? path_[i - 1] : seg_start_, path_[i], path_[i + 1], turn_in_place_angle)) return dist;
    }
    return std::numeric_limits<double>::infinity();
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

    auto segmentDist = [&](const geometry_msgs::msg::Pose2D& a, const geometry_msgs::msg::Pose2D& b) {
        const double t = std::clamp(segmentT(a, b), 0.0, 1.0);
        return std::hypot(a.x + t * (b.x - a.x) - x, a.y + t * (b.y - a.y) - y);
    };

    // Pop waypoints the robot has passed: it's beyond the end of their segment, or it cut the
    // corner onto the next segment (past its start, and closer to it). Without the second
    // test, a cut corner left the lookahead point measured from the old segment right under
    // the robot, and it spun in place for minutes (Event 2, arena 7). Only with stop_at_corners:
    // it pops 90-degree corners early, so the robot stops to turn there instead of curving
    // through (Event 1 lap 2.6 s slower at 0.4 m/s).
    // The last waypoint is never popped: the goal check in computeVelocityCommands handles it.
    // With stop_at_corners the robot drives right up to a sharp corner (see below): pop it 2 cm
    // short, so the lookahead point isn't left millimetres away.
    // Without it, a corner cut by millimetres is still popped once the robot is corner_passed along the
    // next segment: Event 1's lap stalled 15 cm after two corners (robot, 0.3 m/s), turning back to the
    // lookahead point it had just passed. Later than that rule, so the curve itself stays as it was.
    auto pastCorner = [&]() {
        const double len = std::hypot(path_[1].x - path_[0].x, path_[1].y - path_[0].y);
        return segmentT(path_[0], path_[1]) * len > corner_passed &&
               segmentDist(path_[0], path_[1]) < segmentDist(seg_start_, path_[0]);
    };
    while (path_.size() > 1 &&
           (segmentT(seg_start_, path_[0]) >= 1.0 || pastCorner() ||
            (stop_at_corners && std::hypot(path_[0].x - x, path_[0].y - y) < 0.02) ||
            (stop_at_corners && segmentT(path_[0], path_[1]) > 0.0 &&
             segmentDist(path_[0], path_[1]) < segmentDist(seg_start_, path_[0])))) {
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
    auto before = seg_start_;   // the waypoint before p
    for (size_t i = 0; i < path_.size(); ++i) {
        const auto& p = path_[i];
        const double seg = std::hypot(p.x - ax, p.y - ay);
        if (seg >= remaining) {
            target_x = ax + (p.x - ax) * remaining / seg;
            target_y = ay + (p.y - ay) * remaining / seg;
            return true;
        }
        // stop_at_corners: the point stays at a sharp corner, so the robot drives to it and turns
        // there instead of curving in early (with the 0.15 m lookahead it was still 23 deg off
        // the new segment 5 cm past a 65 deg corner)
        if (stop_at_corners && i + 1 < path_.size() && isSharp(before, p, path_[i + 1], turn_in_place_angle)) {
            target_x = p.x;
            target_y = p.y;
            return true;
        }
        remaining -= seg;
        ax = p.x;
        ay = p.y;
        before = p;
    }

    // Less than lookahead_distance of path left: steer to the goal
    target_x = path_.back().x;
    target_y = path_.back().y;
    return true;
}
