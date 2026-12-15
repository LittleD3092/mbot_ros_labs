#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include "common/particle_filter.hpp"
#include "common/utils.hpp"
#include "common/mapping.hpp"
#include "common/moving_laser_scan.hpp"

#include <cmath>

class SLAMNode final : public rclcpp::Node
{
public:
    SLAMNode()
    : Node("mbot_slam_node"),
      tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
      tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)),
      grid_(10.0, 10.0, 0.02, -5.0, -5.0)
    {
        // See kMaxTurnPerScanForMapping. A parameter so it can be compared without rebuilding.
        max_turn_per_scan_for_mapping_ = declare_parameter<double>(
            "max_turn_per_scan_for_mapping", kMaxTurnPerScanForMapping);
        // The arena's walls are 4 mm thick and seen from both sides. With the map a few cm off, beams
        // ending on the second side passed through the wall drawn from the first one and erased it:
        // holes of up to 38 cm, and paths through them (sim, Event 3). A beam doesn't clear walls
        // this close before its end [m]. 0: off.
        keep_walls_ = declare_parameter<double>("keep_walls", 0.0);

        // Particle filter
        particle_filter_ = std::make_unique<ParticleFilter>();

        // Transform broadcaster for map -> odom
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Publishers
        pose_pub_  = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/estimated_pose", 10);
        cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/particle_cloud", 10);
        est_path_pub_ = create_publisher<nav_msgs::msg::Path>("/estimated_path", 10);
        odom_path_pub_ = create_publisher<nav_msgs::msg::Path>("/odom_path", 10);
        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(1).transient_local());

        // Timer to periodically publish map
        map_timer_ = create_wall_timer(std::chrono::milliseconds(500),
                                       std::bind(&SLAMNode::publishMap, this));

        // Subscriptions
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 20,
            std::bind(&SLAMNode::scanCallback, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "SLAM node initialized. Waiting for first scan...");
    }
    
private:
    std::unique_ptr<ParticleFilter> particle_filter_;
    std::unique_ptr<tf2_ros::TransformBroadcaster>     tf_broadcaster_;
    std::shared_ptr<tf2_ros::Buffer>                   tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener>        tf_listener_;

    OccupancyGrid                    grid_;
    nav_msgs::msg::OccupancyGrid     map_msg_;

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr est_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    rclcpp::TimerBase::SharedPtr map_timer_;

    nav_msgs::msg::Path est_path_;
    nav_msgs::msg::Path odom_path_;

    geometry_msgs::msg::Pose prev_est_pose_;

    bool has_initialized_{false};

    // Don't update the map from a scan if the robot turned more than this between scans [rad].
    // 0.05 rad per scan ~= 0.4 rad/s at the A1's ~7.5 Hz. Raise it if corners stay unmapped.
    static constexpr double kMaxTurnPerScanForMapping = 0.03;  // was 0.08, and 0.05 before the deskew fix
    // Note: the lidar runs at ~10 Hz (0.098 s/scan in mbot_rosbags/slam_test), so the
    // controller's max turn rate (pi/4 rad/s) is ~0.077 rad/scan, and 0.03 maps scans only
    // below ~0.3 rad/s. With 0.08 every turning scan was mapped; any heading error during
    // the turn was drawn into the map. In the sim (same recorded runs replayed), 0.03 cut
    // SLAM's worst position error from ~11.5 to ~9 cm and still mapped 100% of final_map.
    double max_turn_per_scan_for_mapping_ = kMaxTurnPerScanForMapping;
    double keep_walls_ = 0.0;

    // Scan callback

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
    {
        const double scan_duration =
            (scan->ranges.size() > 1 && scan->time_increment > 0.0)
            ? scan->time_increment * static_cast<double>(scan->ranges.size() - 1)
            : 0.0;

        const rclcpp::Time scan_end_time =
            scan->header.stamp + rclcpp::Duration::from_seconds(scan_duration);

        nav_msgs::msg::Odometry odom_msg;

        try {
            geometry_msgs::msg::TransformStamped tf_odom_base =
                tf_buffer_->lookupTransform(
                    "odom", "base_footprint", scan_end_time,
                    rclcpp::Duration::from_seconds(0.1));

            tf2::Quaternion q;
            tf2::fromMsg(tf_odom_base.transform.rotation, q);

            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "ODOM: x=%.2f y=%.2f yaw=%.2f degrees",
                tf_odom_base.transform.translation.x,
                tf_odom_base.transform.translation.y,
                yaw * 180.0 / M_PI);

            odom_msg.header = tf_odom_base.header;
            odom_msg.pose.pose.position.x = tf_odom_base.transform.translation.x;
            odom_msg.pose.pose.position.y = tf_odom_base.transform.translation.y;
            odom_msg.pose.pose.position.z = tf_odom_base.transform.translation.z;
            odom_msg.pose.pose.orientation = tf_odom_base.transform.rotation;

        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(get_logger(), "Failed to lookup odom transform: %s", ex.what());
            return;
        }

        if (!has_initialized_) {
            try {
                particle_filter_->initialize(odom_msg.pose.pose, odom_msg);

                MovingLaserScan initial_scan(
                    *scan, odom_msg.pose.pose, odom_msg.pose.pose);
                updateGrid(initial_scan);

                prev_est_pose_ = odom_msg.pose.pose;
                broadcastTf(odom_msg.pose.pose, odom_msg.pose.pose, scan_end_time);
                has_initialized_ = true;

                RCLCPP_INFO(get_logger(), "Particles are initialized at odometry pose.");

            } catch (tf2::TransformException &ex) {
                RCLCPP_WARN(get_logger(), "Failed to initialize SLAM: %s", ex.what());
                return;
            }

        } else {
            const auto est_pose =
                particle_filter_->update(odom_msg, *scan, map_msg_);

            // Interpolate the scan between the last estimate pose and current est pose.
            // Skip adding scans to the map while turning fast: heading error is largest then
            // and those scans smear walls. Localization above still runs on every scan.
            const double turn = std::abs(angleDiff(yawFromQuaternion(est_pose.orientation),
                                                   yawFromQuaternion(prev_est_pose_.orientation)));
            if (turn < max_turn_per_scan_for_mapping_) {
                MovingLaserScan deskewed_scan(*scan, prev_est_pose_, est_pose);
                updateGrid(deskewed_scan);
            }
            prev_est_pose_ = est_pose;

            // Broadcast map -> odom transform
            broadcastTf(est_pose, odom_msg.pose.pose, scan_end_time);

            publishEstPose(est_pose, scan_end_time);
            publishCloud(scan_end_time);
            publishEstPath(est_pose, scan_end_time);
            publishOdomPath(odom_msg.pose.pose, scan_end_time);
        }
    }

    void updateGrid(const MovingLaserScan &scan)
    {
        for (const auto& ray : scan)
        {
            // Long beams: clear free space only up to the cap, never mark an endpoint.
            // (NaN / inf / < range_min / > range_max beams were already dropped in MovingLaserScan.)
            const bool beyond_cap = ray.range > OccupancyGrid::kMaxMappingRange;
            const float range = beyond_cap ? OccupancyGrid::kMaxMappingRange : ray.range;

            auto ray_cells = bresenhamRayTrace(
                ray.origin.x, ray.origin.y, ray.theta + M_PI, range, grid_); // + pi for backward mounted lidar

            if (!ray_cells.empty()) {
                const auto [last_x, last_y] = ray_cells.back();
                const double keep = beyond_cap ? 0.0 : keep_walls_ / grid_.getResolution();   // cells
                for (size_t j = 0; j + 1 < ray_cells.size(); ++j) {
                    if (keep > 0.0 && grid_.isWall(ray_cells[j].first, ray_cells[j].second) &&
                        std::hypot(ray_cells[j].first - last_x, ray_cells[j].second - last_y) <= keep) {
                        continue;
                    }
                    grid_.markCellFree(ray_cells[j].first, ray_cells[j].second);
                }
                if (beyond_cap) continue;

                // Calculate endpoint in world coordinates.
                const float end_x = ray.origin.x + range * std::cos(ray.theta + M_PI);
                const float end_y = ray.origin.y + range * std::sin(ray.theta + M_PI);

                // Convert endpoint to grid coordinates.
                auto [end_grid_x, end_grid_y] = grid_.worldToGrid(end_x, end_y);
                // Mark endpoint occupied only if inside the map.
                if (grid_.gridToIndex(end_grid_x, end_grid_y) >= 0) {
                    grid_.markCellOccupied(end_grid_x, end_grid_y);
                }
            }
        }

        // Cache the map message for the particle filter
        map_msg_ = buildMapMessage();
    }
    
    nav_msgs::msg::OccupancyGrid buildMapMessage()
    {
        nav_msgs::msg::OccupancyGrid map_msg;
        map_msg.header.frame_id = "map";
        map_msg.header.stamp = this->now();

        map_msg.info.resolution = grid_.getResolution();
        map_msg.info.width = grid_.getWidth();
        map_msg.info.height = grid_.getHeight();
        map_msg.info.origin.position.x = grid_.getOriginX();
        map_msg.info.origin.position.y = grid_.getOriginY();
        map_msg.info.origin.position.z = 0;
        map_msg.info.origin.orientation.w = 1.0;

        map_msg.data = grid_.getOccupancyGrid();
        return map_msg;
    }

    void publishMap()
    {
        nav_msgs::msg::OccupancyGrid map_msg = buildMapMessage();
        map_pub_->publish(map_msg);
    }

    // Helpers: publish pose/cloud
    void publishEstPose(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp) const
    {
        geometry_msgs::msg::PoseWithCovarianceStamped msg;
        msg.header.stamp    = stamp;
        msg.header.frame_id = "map";
        msg.pose.pose       = pose;

        pose_pub_->publish(msg);
    }

    void publishCloud(const rclcpp::Time &stamp) const
    {
        const auto &particles = particle_filter_->particleCloud().particles;

        // Downsample: show only every Nth particle
        static constexpr int DOWNSAMPLE = 2;

        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.frame_id = "map";
        cloud.header.stamp = stamp;
        cloud.height = 1;
        cloud.width = (particles.size() + DOWNSAMPLE - 1) / DOWNSAMPLE;

        // Set fields: X, Y, Z
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2Fields(3,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32);
        modifier.resize(cloud.width);

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

        for (size_t i = 0; i < particles.size(); i += DOWNSAMPLE) {
            *iter_x = particles[i].pose.position.x;
            *iter_y = particles[i].pose.position.y;
            *iter_z = particles[i].pose.position.z + 0.02;  // slight offset for visibility
            ++iter_x; ++iter_y; ++iter_z;
        }

        cloud_pub_->publish(cloud);
    }

    void publishEstPath(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp)
    {
        est_path_.header.frame_id = "map";
        est_path_.header.stamp = stamp;

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "map";
        pose_stamped.header.stamp = stamp;
        pose_stamped.pose = pose;
        est_path_.poses.push_back(pose_stamped);

        est_path_pub_->publish(est_path_);
    }

    void publishOdomPath(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp)
    {
        odom_path_.header.frame_id = "odom";
        odom_path_.header.stamp = stamp;

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "odom";
        pose_stamped.header.stamp = stamp;
        pose_stamped.pose = pose;
        odom_path_.poses.push_back(pose_stamped);

        odom_path_pub_->publish(odom_path_);
    }

    void broadcastTf(const geometry_msgs::msg::Pose  &map_base,
                     const geometry_msgs::msg::Pose  &odom_base,
                     const rclcpp::Time              &stamp) const
    {
        tf2::Transform tf_map_base;
        tf2::fromMsg(map_base, tf_map_base);

        tf2::Transform tf_odom_base;
        tf2::fromMsg(odom_base, tf_odom_base);

        const tf2::Transform tf_map_odom = tf_map_base * tf_odom_base.inverse();

        geometry_msgs::msg::TransformStamped out;
        out.header.stamp    = stamp;
        out.header.frame_id = "map";
        out.child_frame_id  = "odom";
        out.transform       = tf2::toMsg(tf_map_odom);

        tf_broadcaster_->sendTransform(out);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SLAMNode>());
    rclcpp::shutdown();
    return 0;
}
