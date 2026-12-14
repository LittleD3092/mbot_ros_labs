#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <memory>
#include <optional>
#include <cmath>
#include <algorithm>
#include <limits>
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

// To switch planners, change the include and the type of Planner below.
#include "planners/astar_planner.hpp"
// #include "planners/theta_star_planner.hpp"
// #include "planners/example_planner.hpp"

using Planner = AStarPlanner;
// using Planner = ThetaStarPlanner;
// using Planner = ExamplePlanner;

class NavigationNode : public rclcpp::Node
{
public:
    NavigationNode()
        : Node("navigation_node")
    {
        // Declare and get pose_source parameter
        this->declare_parameter<std::string>("pose_source", "manual");
        pose_source_ = this->get_parameter("pose_source").as_string();

        RCLCPP_INFO(this->get_logger(), "Pose source: %s", pose_source_.c_str());

        // Publishers
        waypoints_pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "/planned_path", 10);

        // Setup TF listener if using TF mode
        if (pose_source_ == "tf") {
            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            // Create a timer to periodically update robot pose from TF
            tf_update_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(1000),
                std::bind(&NavigationNode::updateRobotPose, this));

            RCLCPP_INFO(this->get_logger(), "Using TF-based pose lookup");
        } else {
            // Subscribe to /initialpose topic in manual mode
            initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "/initialpose",
                rclcpp::QoS(10),
                std::bind(&NavigationNode::initialPoseCallback, this, std::placeholders::_1));

            RCLCPP_INFO(this->get_logger(), "Using manual pose from RViz");
        }

        // Subscriptions
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));

        goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose",
            rclcpp::QoS(10),
            std::bind(&NavigationNode::goalPoseCallback, this, std::placeholders::_1));
    }

private:
    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;

    // Publishers
    rclcpp::Publisher<mbot_interfaces::msg::Pose2DArray>::SharedPtr waypoints_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    // Data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::optional<geometry_msgs::msg::Pose2D> robot_pose_;
    std::optional<geometry_msgs::msg::Pose2D> goal_pose_;
    double goal_reached_threshold_ = 0.15;

    // The path the controller is following. Kept until it is no longer clear,
    // so the controller isn't handed a slightly different path every second.
    std::optional<mbot_interfaces::msg::Pose2DArray> current_path_;
    // Clearance (m) a kept path must still have. Lower than the planner's
    // kMinClearance (0.13) on purpose (hysteresis): smoothed paths run right at
    // the planner's limit, and small map updates pushed them ~0.5 cm under it,
    // which replanned (and turned the robot) every few seconds. 0.11 still
    // leaves 1 cm around the 0.10 m robot radius.
    double path_clearance_ = 0.11;
    // What current_path_ must still have: path_clearance_, or what it had when planned if that is
    // less. A diagonal step of A* passes a cell A* didn't check: at 0.108 m the fresh path was
    // "blocked" at once, replanned the same way 10 times a second, and the robot stood still
    // (sim, Event 3 layout 4). Never below the robot's radius.
    double kept_clearance_ = 0.11;
    static constexpr double kLeastClearance = 0.0995;   // 0.10 m, less rounding
    // planPath doesn't send the controller waypoints closer than this to the robot (m)
    static constexpr double kSkipRadius = 0.08;
    // Clearance (m) for a second planning try when there is no path with kMinClearance.
    // Same as path_clearance_, so the path isn't immediately "blocked" again.
    static constexpr float kFallbackClearance = 0.11f;

    // Planners
    Planner planner_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Configuration
    std::string pose_source_;  // "manual" or "tf"
    rclcpp::TimerBase::SharedPtr tf_update_timer_;

    // Subscribers callbacks
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
        dist_grid_.computeDistFromMap(*msg);
        // RCLCPP_INFO(this->get_logger(), "Updated distance grid from map");
        // Check the path against the new map now, not at the next 1 s timer tick: a tag box
        // (below the lidar) is added only when the camera sees it, which can be ~1.5 s before
        // the robot reaches it.
        if (pose_source_ == "tf") updateRobotPose();
    }

    void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        // This callback is used for visualizing planned path, for testing only
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg->pose.pose.position.x;
        pose2d.y     = msg->pose.pose.position.y;
        pose2d.theta = yawFromQuaternion(msg->pose.pose.orientation);

        robot_pose_ = pose2d;
        RCLCPP_INFO(this->get_logger(), "Received initial pose: (%.2f, %.2f, %.2f)",
                    pose2d.x, pose2d.y, pose2d.theta);

        // If we already have a goal, replan
        if (goal_pose_) {
            planPath();
        }
    }

    void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        // Extract Pose2D from PoseStamped
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg->pose.position.x;
        pose2d.y     = msg->pose.position.y;
        pose2d.theta = yawFromQuaternion(msg->pose.orientation);

        goal_pose_ = pose2d;
        RCLCPP_INFO(this->get_logger(), "Received goal pose: (%.2f, %.2f, %.2f)",
                    pose2d.x, pose2d.y, pose2d.theta);

        // Plan path immediately if we have robot pose. Read it now: right after localization
        // the 1 s timer may not have, and it then took a goal at the robot's position as reached
        // without planning (no turn to the goal heading).
        if (pose_source_ == "tf") lookupRobotPose();
        if (robot_pose_) {
            planPath();
        }
    }

    // Read the latest map -> base_footprint into robot_pose_. False if TF isn't available.
    bool lookupRobotPose()
    {
        try {
            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);

            geometry_msgs::msg::Pose2D pose;
            pose.x     = transform.transform.translation.x;
            pose.y     = transform.transform.translation.y;
            pose.theta = yawFromQuaternion(transform.transform.rotation);
            robot_pose_ = pose;
            return true;
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Robot pose TF map->base_footprint look up error: %s", ex.what());
            return false;
        }
    }

    void updateRobotPose()
    {
        if (!lookupRobotPose()) return;
        const geometry_msgs::msg::Pose2D pose = *robot_pose_;

        // Check if goal has been reached
        if (goal_pose_) {
            double dx = pose.x - goal_pose_->x;
            double dy = pose.y - goal_pose_->y;
            double dist = std::sqrt(dx * dx + dy * dy);
            if (dist <= goal_reached_threshold_) {
                RCLCPP_INFO(this->get_logger(), "Goal reached.");
                goal_pose_.reset();  // Clear goal so we stop replanning
                current_path_.reset();
            } else if (!current_path_ || !isPathFree(*current_path_, pose)) {
                // Replan only when there is no path or the map changed and the
                // current one is no longer clear. Replanning every second made
                // the robot turn back and forth toward each new first waypoint.
                planPath();
            }
        }
    }

    // Planning
    void planPath()
    {
        if (!latest_map_) {
            RCLCPP_WARN(this->get_logger(), "No map available yet");
            return;
        }

        // Plan from where the robot is now. robot_pose_ is otherwise only updated
        // once a second, so a new goal was planned from a pose up to 1 s old: the
        // path then started behind the moving robot and it turned around to reach it.
        if (pose_source_ == "tf") {
            lookupRobotPose();
        }

        if (!robot_pose_ || !goal_pose_) {
            RCLCPP_WARN(this->get_logger(), "Missing robot_pose or goal_pose");
            return;
        }

        mbot_interfaces::msg::Pose2DArray path;
        bool success = planner_.planPath(dist_grid_, robot_pose_.value(), goal_pose_.value(), path);
        if (!success) {
            // Narrow passages: the true gap can be ~34 cm, which leaves only 8 cm for SLAM
            // to draw the walls too close before the planner's 26 cm (2 x 0.13) no longer
            // fits, and then there's no way home. Try again with less clearance; the robot
            // (0.10 m radius) still fits.
            success = planner_.planPath(dist_grid_, robot_pose_.value(), goal_pose_.value(),
                                        path, kFallbackClearance);
            if (success) {
                RCLCPP_INFO(this->get_logger(), "Planned with the fallback clearance %.2f m.",
                            kFallbackClearance);
            }
        }

        if (!success || path.poses.empty()) {
            RCLCPP_WARN(this->get_logger(), "Failed to plan path from (%.2f, %.2f) to (%.2f, %.2f)",
                        robot_pose_->x, robot_pose_->y, goal_pose_->x, goal_pose_->y);
            // Stop the robot to prevent the robot following an invalid path
            publishWaypoints(mbot_interfaces::msg::Pose2DArray());
            current_path_.reset();
            return;
        }

        current_path_ = path;
        kept_clearance_ = path_clearance_;
        double lowest = 0.0;
        isPathFree(path, robot_pose_.value(), &lowest);
        kept_clearance_ = std::clamp(lowest, kLeastClearance, path_clearance_);
        // The first pose is the robot's own (start) cell, or the free cell A* snapped
        // the start to. The robot is already there, so don't send it to the controller:
        // if it's a few cm behind, the controller turns around to reach it.
        // (current_path_ keeps it, for isPathFree's check of the first segment.)
        mbot_interfaces::msg::Pose2DArray waypoints = path;
        if (waypoints.poses.size() > 1) {
            waypoints.poses.erase(waypoints.poses.begin());
        }
        // Also skip the next waypoints while they're within kSkipRadius of the robot.
        // Near a wall, A*'s next corner can be only a few cm away in a different direction
        // than the rest of the path; the controller turned to face it first, often the
        // opposite way to the turn it was already making. Only skip if driving straight
        // to the waypoint after it keeps path_clearance_.
        const auto& r = robot_pose_.value();
        while (waypoints.poses.size() > 1 &&
               std::hypot(waypoints.poses[0].x - r.x, waypoints.poses[0].y - r.y) < kSkipRadius &&
               isSegmentClear(r, waypoints.poses[1], path_clearance_)) {
            waypoints.poses.erase(waypoints.poses.begin());
        }
        publishWaypoints(waypoints);
        publishPath(path);
    }

    // True if every point of the straight line a -> b is at least `clearance` from walls.
    bool isSegmentClear(const geometry_msgs::msg::Pose2D& a, const geometry_msgs::msg::Pose2D& b,
                        double clearance) const
    {
        const double res = dist_grid_.getResolution();
        const double ox = dist_grid_.getOrigin().position.x;
        const double oy = dist_grid_.getOrigin().position.y;
        const double len = std::hypot(b.x - a.x, b.y - a.y);
        const int steps = std::max(1, static_cast<int>(std::ceil(len / (res * 0.5))));
        for (int s = 0; s <= steps; ++s) {
            const int gx = static_cast<int>((a.x + (b.x - a.x) * s / steps - ox) / res);
            const int gy = static_cast<int>((a.y + (b.y - a.y) * s / steps - oy) / res);
            if (!dist_grid_.isCellInGrid(gx, gy) || dist_grid_.getDistance(gx, gy) < clearance) {
                return false;
            }
        }
        return true;
    }

    // True if every segment of path is still at least kept_clearance_ from walls
    // on the current map (same check the planner uses when smoothing).
    // Only the part of the path still ahead of the robot is checked: with SLAM
    // drift, a segment the robot already drove past can slip under the clearance,
    // and replanning for it gave the controller a new path (and a turn) each time.
    // With `lowest`: only measures, the smallest clearance (at most path_clearance_) goes there.
    bool isPathFree(const mbot_interfaces::msg::Pose2DArray& path,
                    const geometry_msgs::msg::Pose2D& robot, double* lowest = nullptr) const
    {
        if (lowest) *lowest = path_clearance_;
        if (path.poses.empty()) return false;
        const double res = dist_grid_.getResolution();
        const double ox = dist_grid_.getOrigin().position.x;
        const double oy = dist_grid_.getOrigin().position.y;

        // Find the segment the robot is on (closest to it) and the robot's
        // projection onto it; checking starts there.
        size_t seg = 0;
        double best = std::numeric_limits<double>::max();
        geometry_msgs::msg::Pose2D from = path.poses.front();
        for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
            const auto& a = path.poses[i];
            const auto& b = path.poses[i + 1];
            const double vx = b.x - a.x, vy = b.y - a.y;
            const double len2 = vx * vx + vy * vy;
            const double u = len2 > 0.0
                ? std::clamp(((robot.x - a.x) * vx + (robot.y - a.y) * vy) / len2, 0.0, 1.0)
                : 0.0;
            geometry_msgs::msg::Pose2D p;
            p.x = a.x + u * vx;
            p.y = a.y + u * vy;
            const double d = std::hypot(robot.x - p.x, robot.y - p.y);
            if (d < best) {
                best = d;
                seg = i;
                from = p;
            }
        }

        for (size_t i = seg; i + 1 < path.poses.size(); ++i) {
            const auto& a = (i == seg) ? from : path.poses[i];
            const auto& b = path.poses[i + 1];
            const double len = std::hypot(b.x - a.x, b.y - a.y);
            const int steps = std::max(1, static_cast<int>(std::ceil(len / (res * 0.5))));
            for (int s = 0; s <= steps; ++s) {
                const double x = a.x + (b.x - a.x) * s / steps;
                const double y = a.y + (b.y - a.y) * s / steps;
                const int gx = static_cast<int>((x - ox) / res);
                const int gy = static_cast<int>((y - oy) / res);
                if (!dist_grid_.isCellInGrid(gx, gy)) {
                    RCLCPP_INFO(this->get_logger(), "Path ahead leaves the map at (%.2f, %.2f). Replanning.", x, y);
                    return false;
                }
                const double clearance = dist_grid_.getDistance(gx, gy);
                if (lowest) {
                    *lowest = std::min(*lowest, clearance);
                } else if (clearance < kept_clearance_) {
                    RCLCPP_INFO(this->get_logger(),
                                "Path ahead blocked: clearance %.3f m < %.3f m at (%.2f, %.2f). Replanning.",
                                clearance, kept_clearance_, x, y);
                    return false;
                }
            }
        }
        return true;
    }

    void publishWaypoints(const mbot_interfaces::msg::Pose2DArray& path)
    {
        waypoints_pub_->publish(path);
    }

    void publishPath(const mbot_interfaces::msg::Pose2DArray& path)
    {
        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = this->now();
        path_msg.header.frame_id = "map";

        for (const auto& pose2d : path.poses) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.stamp = this->now();
            pose_stamped.header.frame_id = "map";
            pose_stamped.pose.position.x = pose2d.x;
            pose_stamped.pose.position.y = pose2d.y;
            pose_stamped.pose.position.z = 0.0;
            pose_stamped.pose.orientation = quaternionFromYaw(pose2d.theta);

            path_msg.poses.push_back(pose_stamped);
        }

        path_pub_->publish(path_msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavigationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
