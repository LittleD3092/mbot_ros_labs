#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "frontier_explorer.hpp"
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"
#include "std_msgs/msg/bool.hpp"

#include <memory>
#include <optional>
#include <algorithm>
#include <cmath>
#include <sstream>

class ExplorationNode : public rclcpp::Node
{
public:
    ExplorationNode()
    : Node("exploration_node")
    {
        // Publishers
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        completion_pub_ = this->create_publisher<std_msgs::msg::Bool>("/exploration_complete", 10);

        // Subscriptions
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&ExplorationNode::mapCallback, this, std::placeholders::_1));
        // Viewpoints for walls the camera has not looked at yet (mbot_competition wall_checker).
        // Visited after the frontiers run out, before going home. None published: as before.
        viewpoint_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
            "/wall_viewpoints", rclcpp::QoS(1).transient_local(),
            [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) { viewpoints_ = msg; });
        // Head home this long after the start whatever is left to do (0: never). Event 2 has a
        // 10 minute limit for exploring and returning.
        return_after_sec_ = this->declare_parameter<double>("return_after_sec", 0.0);
        survey_priority_ = this->declare_parameter<bool>("survey_priority", false);
        // The goals come from RViz (2D Goal Pose): only go home, once every tag is seen or the time is up
        manual_goals_ = this->declare_parameter<bool>("manual_goals", false);
        found_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/all_tags_found", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) { all_found_ = msg->data; });
        // Places to look from before exploring: "x y deg, x y deg, ..." (map frame; Event 3: into each cell)
        std::istringstream places(this->declare_parameter<std::string>("look_first", ""));
        for (std::string place; std::getline(places, place, ',');) {
            geometry_msgs::msg::Pose2D p;
            double deg;
            if (!(std::istringstream(place) >> p.x >> p.y >> deg)) {
                RCLCPP_ERROR(this->get_logger(), "look_first: '%s' is not 'x y deg'", place.c_str());
                continue;
            }
            p.theta = deg * M_PI / 180.0;
            look_first_.push_back(p);
        }

        // Timer to run frontier selection
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0),
            std::bind(&ExplorationNode::timerCallback, this));

        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

private:
    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr viewpoint_sub_;
    geometry_msgs::msg::PoseArray::SharedPtr viewpoints_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr found_sub_;
    bool manual_goals_ = false, all_found_ = false;

    // Timer for periodic frontier selection
    rclcpp::TimerBase::SharedPtr timer_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr completion_pub_;

    // Data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::optional<geometry_msgs::msg::Pose2D> current_goal_;

    // Frontier detection
    FrontierExplorer frontier_explorer_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Exploration state
    std::optional<geometry_msgs::msg::Pose2D> origin_pose_;
    bool is_returning_ = false;
    bool completion_published_ = false;
    int no_frontier_count_ = 0;       // Counter for consecutive "no frontier" results
    int no_frontier_retry_ = 10;      // Give it N retries before returning to origin
    double goal_reached_threshold_ = 0.15;

    // Wall viewpoints (after the frontiers) and the time limit
    bool survey_priority_ = false;
    bool last_survey_ = false;
    double return_after_sec_ = 0.0;
    std::vector<geometry_msgs::msg::Pose2D> look_first_;       // still to do
    bool looking_ = false;                                     // current_goal_ is look_first_[0]
    std::optional<rclcpp::Time> look_start_;
    static constexpr double kLookSec = 1.5, kLookGiveUpSec = 30.0;
    std::optional<rclcpp::Time> start_time_;
    bool frontiers_done_ = false;
    bool at_viewpoint_ = false;                    // current_goal_ is a wall viewpoint
    std::optional<rclcpp::Time> arrived_time_;     // reached it; waiting for the camera
    std::vector<geometry_msgs::msg::Pose2D> skipped_;
    static constexpr double kDetour = 1.0;             // m to drive
    static constexpr double kViewpointDwellSec = 8.0;  // give up on a viewpoint after this

    static double dist(const geometry_msgs::msg::Pose2D& a, double x, double y)
    {
        return std::hypot(a.x - x, a.y - y);
    }

    // Facing about the same way (wall_checker can publish one spot with several headings)
    static bool sameHeading(double a, double b, double tolerance)
    {
        return std::abs(std::remainder(a - b, 2.0 * M_PI)) < tolerance;
    }

    // Still a viewpoint wall_checker publishes? (it drops one once the camera has seen its walls)
    bool viewpointPending(const geometry_msgs::msg::Pose2D& g) const
    {
        if (!viewpoints_) return false;
        for (const auto& p : viewpoints_->poses) {
            if (dist(g, p.position.x, p.position.y) < 0.05 &&
                sameHeading(g.theta, yawFromQuaternion(p.orientation), 0.1)) return true;
        }
        return false;
    }

    // Nearest viewpoint not skipped and reachable, less than `within` m to drive. Those with z > 0 only if there are no others.
    std::optional<geometry_msgs::msg::Pose2D> nextViewpoint(const geometry_msgs::msg::Pose2D& robot, bool floor_only = false,
                                                          double within = 1e9)
    {
        std::optional<geometry_msgs::msg::Pose2D> best;
        if (!viewpoints_) return best;
        double best_d = within;
        constexpr double kLater = 1e6;   // m, longer than any way
        // Nearest by driving distance (straight-line nearest can be behind a wall): one search
        const auto paths = frontier_explorer_.pathLengths(robot, dist_grid_);
        std::vector<double> tight;   // with the fallback clearance, if needed
        const double res = dist_grid_.getResolution();
        for (const auto& p : viewpoints_->poses) {
            if (floor_only && p.position.z > 0.0)
                continue;
            geometry_msgs::msg::Pose2D v;
            v.x = p.position.x;
            v.y = p.position.y;
            v.theta = yawFromQuaternion(p.orientation);
            bool skip = false;
            for (const auto& s : skipped_) skip = skip || (dist(s, v.x, v.y) < 0.10 && sameHeading(s.theta, v.theta, 0.5));
            if (skip) continue;
            const int gx = static_cast<int>((v.x - dist_grid_.getOrigin().position.x) / res);
            const int gy = static_cast<int>((v.y - dist_grid_.getOrigin().position.y) / res);
            if (!dist_grid_.isCellInGrid(gx, gy)) continue;
            double d = paths[gy * dist_grid_.getWidth() + gx];
            if (d < 0.0) {   // through a narrow gap, or from a tight spot: as navigation_node, less clearance
                if (tight.empty()) {
                    const double normal = frontier_explorer_.robot_clearance;
                    frontier_explorer_.robot_clearance = frontier_explorer_.fallback_clearance;
                    tight = frontier_explorer_.pathLengths(robot, dist_grid_);
                    frontier_explorer_.robot_clearance = normal;
                }
                d = tight[gy * dist_grid_.getWidth() + gx];
            }
            // Unreachable now: not skipped for good (it was, and with the robot in a tight spot every
            // viewpoint was at once: home with 45 left and a box unseen, sim arena 1)
            if (d < 0.0) continue;
            if (survey_priority_) {
                // Prefer normal-clearance routes and
                // reduce unnecessary turning.
                if (paths[gy * dist_grid_.getWidth() + gx] < 0.0)
                    d += 0.75;
            
                d += 0.25 * std::abs(
                    std::remainder(
                        v.theta - robot.theta,
                        2.0 * M_PI));
            }
            
            if (p.position.z > 0.0) d += kLater;
            if (d >= best_d) continue;
            best = v;
            best_d = d;
        }
        return best;
    }

    // The places to look from first, the first one reachable each time. True while driving to one or standing there.
    // One not reachable yet (the map doesn't show the way) waits: exploring goes on until it is.
    bool lookFirst(const geometry_msgs::msg::Pose2D& robot)
    {
        if (look_first_.empty()) return false;
        if (looking_) {
            const auto p = look_first_.front();
            const double turn = std::remainder(robot.theta - p.theta, 2.0 * M_PI);
            const bool there = dist(p, robot.x, robot.y) <= 0.08 && std::abs(turn) < 0.15;
            if (there && !arrived_time_) arrived_time_ = this->now();
            const bool seen = arrived_time_ && (this->now() - *arrived_time_).seconds() > kLookSec;
            const bool blocked = !arrived_time_ && !frontier_explorer_.isGoalReachable(robot, p, dist_grid_);
            if (!seen && !blocked && (this->now() - *look_start_).seconds() < kLookGiveUpSec) return true;
            RCLCPP_INFO(this->get_logger(), "%s from (%.2f, %.2f).", seen ? "Looked" : "Gave up looking", p.x, p.y);
            look_first_.erase(look_first_.begin());
            looking_ = false;
            arrived_time_.reset();
            current_goal_.reset();
            return lookFirst(robot);
        }
        const auto next = std::find_if(look_first_.begin(), look_first_.end(), [&](const auto& p) {
            return frontier_explorer_.isGoalReachable(robot, p, dist_grid_); });
        if (next == look_first_.end()) return false;
        std::rotate(look_first_.begin(), next, next + 1);      // to the front, the others keep their order
        const auto p = look_first_.front();
        looking_ = true;
        at_viewpoint_ = false;
        arrived_time_.reset();
        look_start_ = this->now();
        current_goal_ = p;
        RCLCPP_INFO(this->get_logger(), "Looking first from (%.2f, %.2f)", p.x, p.y);
        publishGoal(p);
        return true;
    }

    void returnHome(const char* why)
    {
        RCLCPP_INFO(this->get_logger(), "%s Returning to origin.", why);
        current_goal_    = origin_pose_.value();
        is_returning_    = true;
        at_viewpoint_    = false;
        no_frontier_count_ = 0;
        publishGoal(current_goal_.value());
    }

    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
        dist_grid_.computeDistFromMap(*msg);
    }

    void timerCallback()
    {
        if (!latest_map_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for map...");
            return;
        }

        geometry_msgs::msg::Pose2D robot_pose;
        try {
            geometry_msgs::msg::TransformStamped tf = tf_buffer_->lookupTransform(
                "map", "base_footprint", tf2::TimePointZero);

            robot_pose.x     = tf.transform.translation.x;
            robot_pose.y     = tf.transform.translation.y;
            robot_pose.theta = yawFromQuaternion(tf.transform.rotation);
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
            return;
        }

        // Latch origin on first successful pose
        if (!origin_pose_) {
            origin_pose_ = robot_pose;
            start_time_ = this->now();
            RCLCPP_INFO(this->get_logger(), "Origin: (%.2f, %.2f)", origin_pose_->x, origin_pose_->y);
            return;
        }

        if (!is_returning_ && return_after_sec_ > 0.0 &&
            (this->now() - *start_time_).seconds() > return_after_sec_) {
            returnHome("Time limit reached.");
            return;
        }

        if (!is_returning_ && manual_goals_) {
            if (all_found_) returnHome("All tags seen.");
            return;
        }

        if (!is_returning_ && lookFirst(robot_pose)) return;

        // A wall viewpoint is done once wall_checker drops it (the camera saw its walls).
        // Skip it if it can't be reached, or the camera still hasn't seen them a while after
        // arriving.
        if (current_goal_ && at_viewpoint_) {
            const bool arrived = dist(*current_goal_, robot_pose.x, robot_pose.y) <= goal_reached_threshold_;
            if (arrived && !arrived_time_) arrived_time_ = this->now();
            if (!viewpointPending(*current_goal_)) {
                RCLCPP_INFO(this->get_logger(), "Wall viewpoint (%.2f, %.2f) checked.",
                            current_goal_->x, current_goal_->y);
                current_goal_.reset();
            } else if ((arrived_time_ && (this->now() - *arrived_time_).seconds() > kViewpointDwellSec) ||
                       !frontier_explorer_.isGoalReachable(robot_pose, *current_goal_, dist_grid_)) {
                RCLCPP_WARN(this->get_logger(), "Skipping wall viewpoint (%.2f, %.2f).",
                            current_goal_->x, current_goal_->y);
                skipped_.push_back(*current_goal_);
                current_goal_.reset();
            } else {
                return;
            }
            at_viewpoint_ = false;
            arrived_time_.reset();
        }

        // Check if current goal was reached
        if (current_goal_) {
            double dx = robot_pose.x - current_goal_->x;
            double dy = robot_pose.y - current_goal_->y;
            if (std::sqrt(dx * dx + dy * dy) <= goal_reached_threshold_) {
                RCLCPP_INFO(this->get_logger(), "Goal reached.");
                current_goal_.reset();
            } else if (!is_returning_ &&
                       !frontier_explorer_.isGoalReachable(robot_pose, *current_goal_, dist_grid_)) {
                // The map changed (e.g. a wall that was unknown got mapped) and the goal
                // can no longer be reached. Drop it and pick a new one below.
                RCLCPP_WARN(this->get_logger(), "Goal (%.2f, %.2f) is no longer reachable. Picking a new one.",
                            current_goal_->x, current_goal_->y);
                current_goal_.reset();
            } else {
                return;  // Still navigating — navigation_node replans on its own timer
            }
        }

        // Return to origin once exploration is done
        if (is_returning_) {
            double dx = robot_pose.x - origin_pose_->x;
            double dy = robot_pose.y - origin_pose_->y;

            if (std::sqrt(dx * dx + dy * dy) <= goal_reached_threshold_
                && !completion_published_) {

                std_msgs::msg::Bool msg;
                msg.data = true;
                completion_pub_->publish(msg);

                completion_published_ = true;

                RCLCPP_INFO(
                    this->get_logger(),
                    "Returned to origin. Exploration complete.");
            }
            return;
        }

        // Interleave reachable floor surveys with mapping,
        // but alternate with frontier selection so camera
        // coverage cannot starve map expansion.
        if (survey_priority_ &&
            !frontiers_done_ &&
            !last_survey_) {
        
            if (auto v = nextViewpoint(robot_pose, true)) {
                current_goal_ = v;
                at_viewpoint_ = true;
                last_survey_ = true;
                publishGoal(*v);
                return;
            }
        }
        
        last_survey_ = false;
        
        // Frontiers done: look at the walls
        // the camera missed, then go home
        if (frontiers_done_) {
            // A viewpoint trip can open new frontiers (e.g. a corridor seen from its mouth): explore
            // them first. shortcut: can go back and forth with a frontier that never clears;
            // return_after_sec bounds it.
            if (auto goal = frontier_explorer_.selectGoal(robot_pose, dist_grid_)) {
                RCLCPP_INFO(this->get_logger(), "New frontier seen while checking walls: exploring again.");
                frontiers_done_ = false;
                no_frontier_count_ = 0;
                current_goal_ = goal.value();
                RCLCPP_INFO(this->get_logger(), "New goal: (%.2f, %.2f)", current_goal_->x, current_goal_->y);
                publishGoal(current_goal_.value());
                return;
            }
            if (auto v = nextViewpoint(robot_pose)) {
                current_goal_ = v;
                at_viewpoint_ = true;
                RCLCPP_INFO(this->get_logger(), "Wall viewpoint: (%.2f, %.2f), facing %.0f deg",
                            v->x, v->y, v->theta * 180.0 / M_PI);
                publishGoal(*v);
            } else {
                returnHome(viewpoints_ ? "All walls checked." : "Exploration done.");
            }
            return;
        }

        // Mapping, and a dead end close by the camera hasn't looked into (Event 2): now, not on a trip back later
        if (!survey_priority_) {
            if (auto v = nextViewpoint(robot_pose, true, kDetour)) {
                current_goal_ = v;
                at_viewpoint_ = true;
                RCLCPP_INFO(this->get_logger(), "Close by: (%.2f, %.2f), facing %.0f deg", v->x, v->y, v->theta * 180.0 / M_PI);
                publishGoal(*v);
                return;
            }
        }

        // Select the next frontier goal
        auto goal = frontier_explorer_.selectGoal(robot_pose, dist_grid_);
        if (!goal) {
            no_frontier_count_++;
            RCLCPP_WARN(this->get_logger(), "No frontier found (%d/%d).",
                        no_frontier_count_, no_frontier_retry_);
            if (no_frontier_count_ >= no_frontier_retry_) {
                if (viewpoints_) {
                    RCLCPP_INFO(this->get_logger(), "Frontiers done. Checking the walls the camera missed.");
                    frontiers_done_ = true;
                } else {
                    returnHome("Exploration done.");
                }
            }
            return;
        }

        no_frontier_count_ = 0;
        current_goal_ = goal.value();
        RCLCPP_INFO(this->get_logger(), "New goal: (%.2f, %.2f)",
                    current_goal_->x, current_goal_->y);
        publishGoal(current_goal_.value());
    }

    void publishGoal(const geometry_msgs::msg::Pose2D& goal)
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp    = this->now();
        msg.header.frame_id = "map";
        msg.pose.position.x = goal.x;
        msg.pose.position.y = goal.y;
        msg.pose.position.z = 0.0;
        msg.pose.orientation = quaternionFromYaw(goal.theta);
        goal_pub_->publish(msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ExplorationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
