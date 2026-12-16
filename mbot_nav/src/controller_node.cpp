#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <mbot_interfaces/msg/pose2_d_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>

// To switch controllers, change the include and the type of Controller below.
// #include "controllers/rtr_controller.hpp"
#include "controllers/pure_pursuit_controller.hpp"
// #include "controllers/example_controller.hpp"

// using Controller = RTRController;
using Controller = PurePursuitController;
// using Controller = ExampleController;

class ControllerNode : public rclcpp::Node
{
public:
    ControllerNode() : Node("controller_node")
    {
        this->declare_parameter<bool>("use_localization", false);
        use_localization_ = this->get_parameter("use_localization").as_bool();
        // Speed limits; defaults are the controller's own (event1.launch.py raises them for the speed run)
        controller_.linear_speed = declare_parameter<double>("linear_speed", controller_.linear_speed);
        controller_.angular_speed_limit =
            declare_parameter<double>("angular_speed_limit", controller_.angular_speed_limit);

        if (use_localization_) {
            RCLCPP_INFO(get_logger(), "Using LOCALIZATION mode (TF map->base_footprint)");
            tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
            // Short lookahead near walls (see PurePursuitController::walls). Off by default so
            // Event 1's robot-tuned run is unchanged; launch files that turn it on remap /map
            // to the planner's map (/map_nav in Event 2: walls plus tag boxes).
            controller_.stop_at_corners = declare_parameter<bool>("stop_at_corners", false);
            controller_.corner_decel = declare_parameter<double>("corner_decel", 0.0);   // Event 3 sets it
            if (declare_parameter<bool>("use_wall_map", false)) {
                map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
                    "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
                    [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
                        dist_grid_.computeDistFromMap(*msg);
                        controller_.walls = &dist_grid_;
                    });
            }
        } else {
            RCLCPP_INFO(get_logger(), "Using ODOMETRY mode (/odom topic)");
            odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                "/odom", rclcpp::SensorDataQoS(),
                [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                    current_x_     = msg->pose.pose.position.x;
                    current_y_     = msg->pose.pose.position.y;
                    current_theta_ = yawFromQuaternion(msg->pose.pose.orientation);
                });
        }

        waypoints_sub_ = create_subscription<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local(),
            [this](const mbot_interfaces::msg::Pose2DArray::SharedPtr msg) {
                controller_.setPlan(msg->poses, current_x_, current_y_);
                RCLCPP_INFO(get_logger(), "Received %zu waypoints", msg->poses.size());
            });

        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { timerCallback(); });

        RCLCPP_INFO(get_logger(), "ControllerNode initialized");
    }

private:
    bool   use_localization_{false};
    double current_x_{0}, current_y_{0}, current_theta_{0};

    Controller controller_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr            odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr       map_sub_;
    ObstacleDistanceGrid dist_grid_;
    rclcpp::Subscription<mbot_interfaces::msg::Pose2DArray>::SharedPtr  waypoints_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr             cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr                                        timer_;

    std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    void timerCallback()
    {
        if (use_localization_) {
            try {
                // Latest map->odom with the latest odom->base. A plain lookup takes the last time both
                // have: map->odom comes at 7.6 Hz, so that pose was ~150 ms old (220 at worst) on the
                // robot, and with the 6 cm lookahead near walls it weaved along straight paths.
                // Only with stop_at_corners: without it, Event 1's speed run spun at cut corners more
                // often with the newer pose (sim: laps 31-42 s instead of 29-34 s).
                auto tf = controller_.stop_at_corners
                    ? tf_buffer_->lookupTransform("map", tf2::TimePointZero,
                                                  "base_footprint", tf2::TimePointZero, "odom")
                    : tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
                current_x_     = tf.transform.translation.x;
                current_y_     = tf.transform.translation.y;
                current_theta_ = yawFromQuaternion(tf.transform.rotation);
            } catch (tf2::TransformException& ex) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Cannot get map->base_footprint: %s", ex.what());
                return;
            }
        }

        auto cmd = controller_.computeVelocityCommands(current_x_, current_y_, current_theta_);
        cmd_vel_pub_->publish(cmd);
    }

};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControllerNode>());
    rclcpp::shutdown();
    return 0;
}
