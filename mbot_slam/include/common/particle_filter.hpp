#pragma once

#include "common/action_model.hpp"
#include "common/sensor_model.hpp"
#include "common/mapping.hpp"
#include "common/likelihood_field.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_msgs/msg/particle_cloud.hpp>

#include <cmath>
#include <vector>
#include <random>

// ParticleFilter class
class ParticleFilter
{
public:
    // Configuration constants
    static constexpr int NUM_PARTICLES = 600;
    // Pose estimate = weighted mean of only the best ESTIMATE_TOP_FRACTION of particles.
    // 1.0 = all particles (the weights already favour the good ones). Was 0.1: the mean of
    // only the best 60 jumps from scan to scan, and that jitter gets drawn into the map
    // (in the sim, 1.0 cut SLAM's drift by about a third).
    static constexpr double ESTIMATE_TOP_FRACTION = 1.0;

    // ---- Global localization (start pose unknown): grid search ----
    // Every free position GLOBAL_XY_STEP apart (at least GLOBAL_MIN_CLEARANCE from a wall:
    // below the robot's 0.10 m radius, since saved maps often draw walls a few cm too close),
    // at every heading GLOBAL_YAW_STEP apart, is scored with GLOBAL_COARSE_RAYS rays. The best
    // GLOBAL_CANDIDATES distinct poses are refined with more rays, then ranked by the fraction
    // of rays ending within GLOBAL_HIT_DISTANCE of a wall.
    static constexpr double GLOBAL_MIN_CLEARANCE = 0.08;
    static constexpr double GLOBAL_XY_STEP       = 0.05;                 // m
    static constexpr double GLOBAL_YAW_STEP      = 3.0 * M_PI / 180.0;   // rad
    static constexpr int    GLOBAL_COARSE_RAYS   = 90;
    static constexpr int    GLOBAL_RAY_STRIDE    = 4;     // refining: every 4th ray (1080 -> 270)
    static constexpr int    GLOBAL_CANDIDATES    = 40;
    // A ray scores 1 - (d / radius)^2 if it ends d < radius from a wall. The coarse radius
    // covers the grid's error (2.5 cm, plus 1.5 deg of heading on rays up to ~2 m).
    static constexpr double GLOBAL_COARSE_RADIUS = 0.10;
    static constexpr double GLOBAL_HIT_DISTANCE  = 0.05;
    // Distances in the field are capped here (m); must exceed the radii above.
    static constexpr double GLOBAL_MAX_FIELD_DISTANCE = 0.5;
    // Accept the best pose only if at least this fraction of rays hit walls there ...
    static constexpr double GLOBAL_MIN_HIT_FRACTION = 0.5;
    // ... and no pose elsewhere (GLOBAL_DISTINCT_XY away, or turned GLOBAL_DISTINCT_YAW)
    // fits within GLOBAL_AMBIGUITY_MARGIN of it. Otherwise the spot looks like another one:
    // no pose is given, and the search repeats on the next scan (drive a little to resolve it).
    static constexpr double GLOBAL_AMBIGUITY_MARGIN = 0.03;
    static constexpr double GLOBAL_DISTINCT_XY      = 0.30;                 // m
    static constexpr double GLOBAL_DISTINCT_YAW     = 30.0 * M_PI / 180.0;  // rad

    explicit ParticleFilter(int num_particles = NUM_PARTICLES);

    // Initialize all particles at 'pose' and set the action model odometry baseline.
    void initialize(const geometry_msgs::msg::Pose& pose, const nav_msgs::msg::Odometry& odom);

    // Start localizing without a known pose. Each following update() grid-searches the map for
    // the pose that fits the scan (see GLOBAL_* above). Once one pose fits clearly better than
    // anywhere else, the particles start there and update() goes back to normal tracking.
    // False if the map has no free space.
    bool initializeGlobal(const nav_msgs::msg::OccupancyGrid& map);
    // True from initializeGlobal() until a pose is found.
    bool isGlobalLocalizing() const { return global_active_; }
    // Searches run so far.
    int  globalUpdates() const { return global_updates_; }

    // Main update cycle
    // Full MCL step: prediction + measurement + resample
    // Returns best-estimate pose in the map frame
    geometry_msgs::msg::Pose update(const nav_msgs::msg::Odometry&      odom,
                                    const sensor_msgs::msg::LaserScan&  scan,
                                    const nav_msgs::msg::OccupancyGrid& map);

    // Getters
    const geometry_msgs::msg::Pose&       poseEstimate() const { return pose_estimate_; }
    const nav2_msgs::msg::ParticleCloud&  particleCloud() const { return particle_cloud_; }
    SensorModel&                          sensorModel()        { return sensor_model_; }
    // True if the last update() ran the filter (robot moved); false if it returned early.
    bool                                  lastUpdateRan() const { return last_update_ran_; }

private:
    nav2_msgs::msg::ParticleCloud resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud) const;
    // Resample to 'count' particles (may differ from the cloud's size).
    nav2_msgs::msg::ParticleCloud resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud,
                                                    int count) const;
    geometry_msgs::msg::Pose computeEstimatePose(const nav2_msgs::msg::ParticleCloud& cloud) const;

    // One global-localization search (see initializeGlobal).
    geometry_msgs::msg::Pose globalUpdate(const nav_msgs::msg::Odometry& odom,
                                          const sensor_msgs::msg::LaserScan& scan);

    // (Optional) Replace a fraction of low-quality particles with random poses
    void reinvigorateParticles(nav2_msgs::msg::ParticleCloud& cloud);

    // Data members
    int                           num_particles_;   // number of particles
    nav2_msgs::msg::ParticleCloud particle_cloud_;  // particle cloud with header (frame_id, timestamp) and particles array
    geometry_msgs::msg::Pose      pose_estimate_;   // single best guess
    bool                          last_update_ran_{false};

    // Global localization state
    LikelihoodField                          field_;
    std::vector<std::pair<double, double>>   free_cells_;      // grid positions searched (m)
    bool                                     global_active_{false};
    int                                      global_updates_{0};

    ActionModel               action_model_;    // motion model
    SensorModel               sensor_model_;    // laser likelihood

    mutable std::mt19937      random_gen;       // pseudo-random generator for resampling
};