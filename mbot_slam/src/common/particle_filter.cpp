#include "common/particle_filter.hpp"
#include "common/utils.hpp"
#include "common/moving_laser_scan.hpp"
#include <algorithm>
#include <chrono>
#include <set>
#include <numeric>
#include <cmath>
#include <rclcpp/rclcpp.hpp>

// Constructor
ParticleFilter::ParticleFilter(int num_particles)
: num_particles_(std::max(1, num_particles)),
  action_model_(),
  sensor_model_()
{
    particle_cloud_.particles.resize(num_particles_);

    std::random_device seed_source;
    random_gen = std::mt19937(seed_source());
}

void ParticleFilter::initialize(const geometry_msgs::msg::Pose& pose,
                                const nav_msgs::msg::Odometry& odom)
{
    global_active_ = false;  // a known pose ends any global localization in progress
    particle_cloud_.particles.resize(num_particles_);

    const double w = 1.0 / static_cast<double>(num_particles_);
    RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                "uniform weight initialization %f", w);
    for (auto& p : particle_cloud_.particles) {
        p.pose   = pose;
        p.weight = w;
    }
    pose_estimate_ = pose;
    action_model_.initialize(odom);
}

// Main update cycle
geometry_msgs::msg::Pose ParticleFilter::update(const nav_msgs::msg::Odometry&     odom,
                                                const sensor_msgs::msg::LaserScan& scan,
                                                const nav_msgs::msg::OccupancyGrid& map)
{
    if (global_active_) {
        (void)map;  // scored against the likelihood field built from it in initializeGlobal()
        last_update_ran_ = true;
        return globalUpdate(odom, scan);
    }

    bool moved = action_model_.processOdometry(odom);
    last_update_ran_ = moved;
    if (moved) {
        // only update estimate pose if the robot has moved
        const nav2_msgs::msg::ParticleCloud parent_cloud = particle_cloud_;
        nav2_msgs::msg::ParticleCloud proposal  = action_model_.propagateParticles(particle_cloud_);
        nav2_msgs::msg::ParticleCloud posterior = sensor_model_.weightParticles(proposal, parent_cloud, scan, map);
        pose_estimate_  = computeEstimatePose(posterior);
        particle_cloud_ = resampleParticles(posterior);
    }

    return pose_estimate_;
}

nav2_msgs::msg::ParticleCloud ParticleFilter::resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    return resampleParticles(cloud, num_particles_);
}

nav2_msgs::msg::ParticleCloud ParticleFilter::resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud,
                                                                int count) const
{
    nav2_msgs::msg::ParticleCloud resampled;
    resampled.particles.reserve(count);

    std::uniform_real_distribution<double> unif(0.0, 1.0 / count);
    double random_offset = unif(random_gen);

    // TODO: resample the particles here
    // (void)random_offset; (void)cloud;
    // Systematic resampling
    double cumulative_weight = cloud.particles[0].weight;
    size_t index = 0;

    for (size_t i = 0; i < static_cast<size_t>(count); ++i) {
        const double target = random_offset +
                            static_cast<double>(i) / count;

        while (target > cumulative_weight &&
            index < cloud.particles.size() - 1) {
            ++index;
            cumulative_weight += cloud.particles[index].weight;
        }

        nav2_msgs::msg::Particle particle = cloud.particles[index];
        particle.weight = 1.0 / static_cast<double>(count);

        resampled.particles.push_back(particle);
    }

    return resampled;
}

// (Optional) Replace a fraction of low-quality particles with random poses
// to recover from catastrophic localization failure ("kidnapped robot").
void ParticleFilter::reinvigorateParticles(nav2_msgs::msg::ParticleCloud& cloud)
{
    (void)cloud;
}

// ---------------------------------------------------------------------------------------------
// Global localization
// ---------------------------------------------------------------------------------------------

bool ParticleFilter::initializeGlobal(const nav_msgs::msg::OccupancyGrid& map)
{
    const auto logger = rclcpp::get_logger("particle_filter");

    field_.build(map, GLOBAL_MAX_FIELD_DISTANCE);
    // One position per GLOBAL_XY_STEP square of free space.
    std::set<std::pair<long, long>> taken;
    free_cells_.clear();
    for (const auto& c : field_.freeCells(GLOBAL_MIN_CLEARANCE)) {
        if (taken.insert({std::lround(c.first / GLOBAL_XY_STEP),
                          std::lround(c.second / GLOBAL_XY_STEP)}).second) {
            free_cells_.push_back(c);
        }
    }
    if (free_cells_.empty()) {
        RCLCPP_ERROR(logger, "Global localization: the map has no free cells %.2f m from walls.",
                     GLOBAL_MIN_CLEARANCE);
        return false;
    }
    global_updates_ = 0;
    particle_cloud_.particles.clear();
    global_active_ = true;
    RCLCPP_INFO(logger, "Global localization: searching %zu positions x %d headings.",
                free_cells_.size(), static_cast<int>(std::lround(2.0 * M_PI / GLOBAL_YAW_STEP)));
    return true;
}

geometry_msgs::msg::Pose ParticleFilter::globalUpdate(const nav_msgs::msg::Odometry& odom,
                                                      const sensor_msgs::msg::LaserScan& scan)
{
    const auto logger = rclcpp::get_logger("particle_filter");
    static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
    const auto t_start = std::chrono::steady_clock::now();
    ++global_updates_;

    // Rays in the robot frame (the lidar is mounted backwards, as in SensorModel). Every
    // GLOBAL_RAY_STRIDE-th valid ray for refining; a thinner subset for the grid.
    struct Ray { double range, cos_b, sin_b; };
    std::vector<Ray> rays;
    for (size_t i = 0; i < scan.ranges.size(); i += GLOBAL_RAY_STRIDE) {
        const double r = scan.ranges[i];
        if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max ||
            r > SensorModel::MAX_SCORING_RANGE) {
            continue;
        }
        const double b = scan.angle_min + i * scan.angle_increment + M_PI;
        rays.push_back({r, std::cos(b), std::sin(b)});
    }
    if (rays.size() < 20) {
        RCLCPP_WARN(logger, "Global localization: only %zu usable rays in this scan, skipping it.",
                    rays.size());
        return pose_estimate_;
    }
    std::vector<Ray> coarse_rays;
    const size_t coarse_stride = std::max<size_t>(1, rays.size() / GLOBAL_COARSE_RAYS);
    for (size_t i = 0; i < rays.size(); i += coarse_stride) coarse_rays.push_back(rays[i]);

    auto ray_score = [&](double d, double radius) {
        return d < radius ? 1.0 - (d / radius) * (d / radius) : 0.0;
    };
    auto score_pose = [&](const std::vector<Ray>& rs, double x, double y, double yaw, double radius) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        double score = 0.0;
        for (const auto& ray : rs) {
            score += ray_score(field_.distance(x + ray.range * (c * ray.cos_b - s * ray.sin_b),
                                               y + ray.range * (s * ray.cos_b + c * ray.sin_b)),
                               radius);
        }
        return score;
    };
    auto hit_fraction = [&](double x, double y, double yaw) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        int hits = 0;
        for (const auto& ray : rays) {
            hits += field_.distance(x + ray.range * (c * ray.cos_b - s * ray.sin_b),
                                    y + ray.range * (s * ray.cos_b + c * ray.sin_b)) < GLOBAL_HIT_DISTANCE;
        }
        return static_cast<double>(hits) / rays.size();
    };

    // 1. Grid: every position and heading, coarse rays. Ray offsets precomputed per heading.
    struct Candidate { double x, y, yaw, score, hits; };
    const int n_yaw = static_cast<int>(std::lround(2.0 * M_PI / GLOBAL_YAW_STEP));
    std::vector<std::vector<std::pair<double, double>>> offsets(n_yaw);
    for (int h = 0; h < n_yaw; ++h) {
        const double yaw = -M_PI + h * GLOBAL_YAW_STEP, c = std::cos(yaw), s = std::sin(yaw);
        for (const auto& ray : coarse_rays) {
            offsets[h].emplace_back(ray.range * (c * ray.cos_b - s * ray.sin_b),
                                    ray.range * (s * ray.cos_b + c * ray.sin_b));
        }
    }
    std::vector<Candidate> grid;
    grid.reserve(free_cells_.size() * n_yaw);
    for (const auto& [x, y] : free_cells_) {
        for (int h = 0; h < n_yaw; ++h) {
            double score = 0.0;
            for (const auto& [dx, dy] : offsets[h]) {
                score += ray_score(field_.distance(x + dx, y + dy), GLOBAL_COARSE_RADIUS);
            }
            grid.push_back({x, y, -M_PI + h * GLOBAL_YAW_STEP, score, 0.0});
        }
    }
    std::sort(grid.begin(), grid.end(),
              [](const Candidate& a, const Candidate& b) { return a.score > b.score; });

    // 2. The best GLOBAL_CANDIDATES that are not next to each other.
    auto distinct = [](const Candidate& a, const Candidate& b, double xy, double yaw) {
        return std::hypot(a.x - b.x, a.y - b.y) > xy ||
               std::abs(wrapToPi(a.yaw - b.yaw)) > yaw;
    };
    std::vector<Candidate> candidates;
    for (const auto& g : grid) {
        if (static_cast<int>(candidates.size()) >= GLOBAL_CANDIDATES) break;
        if (std::all_of(candidates.begin(), candidates.end(), [&](const Candidate& c) {
                return distinct(c, g, GLOBAL_XY_STEP * 2.0, GLOBAL_YAW_STEP * 4.0); })) {
            candidates.push_back(g);
        }
    }

    // 3. Refine each by hill climbing with all rays and a shrinking step and radius.
    const double deg = M_PI / 180.0;
    const struct { double xy, yaw, radius; } stages[] = {
        {0.02, 1.0 * deg, 0.10}, {0.01, 0.5 * deg, 0.06}, {0.005, 0.25 * deg, 0.04}};
    for (auto& cand : candidates) {
        for (const auto& st : stages) {
            double best = score_pose(rays, cand.x, cand.y, cand.yaw, st.radius);
            for (int iter = 0; iter < 20; ++iter) {
                bool improved = false;
                const double moves[6][3] = {{st.xy, 0, 0}, {-st.xy, 0, 0}, {0, st.xy, 0},
                                            {0, -st.xy, 0}, {0, 0, st.yaw}, {0, 0, -st.yaw}};
                for (const auto& m : moves) {
                    const double sc = score_pose(rays, cand.x + m[0], cand.y + m[1], cand.yaw + m[2], st.radius);
                    if (sc > best) {
                        best = sc;
                        cand.x += m[0];  cand.y += m[1];  cand.yaw = wrapToPi(cand.yaw + m[2]);
                        improved = true;
                    }
                }
                if (!improved) break;
            }
            cand.score = best;
        }
        cand.hits = hit_fraction(cand.x, cand.y, cand.yaw);
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
        return a.hits != b.hits ? a.hits > b.hits : a.score > b.score; });

    // 4. Accept the best only if it fits well and nothing elsewhere fits nearly as well.
    const Candidate& best = candidates.front();
    const Candidate* rival = nullptr;
    for (const auto& c : candidates) {
        if (distinct(best, c, GLOBAL_DISTINCT_XY, GLOBAL_DISTINCT_YAW)) { rival = &c; break; }
    }
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_start).count();

    // Show the places that fit as well as the best one (all of them, if ambiguous).
    particle_cloud_.particles.clear();
    for (const auto& c : candidates) {
        if (c.hits < best.hits - GLOBAL_AMBIGUITY_MARGIN) continue;
        nav2_msgs::msg::Particle p;
        p.pose.position.x = c.x;  p.pose.position.y = c.y;
        p.pose.orientation = quaternionFromYaw(c.yaw);
        particle_cloud_.particles.push_back(p);
    }

    if (best.hits < GLOBAL_MIN_HIT_FRACTION) {
        RCLCPP_WARN_THROTTLE(logger, steady_clock, 2000, "Global localization: no place fits the scan "
                             "(best %.0f%% of rays on walls). Is this the right map?", 100.0 * best.hits);
        return pose_estimate_;
    }
    if (rival && rival->hits >= best.hits - GLOBAL_AMBIGUITY_MARGIN) {
        RCLCPP_WARN_THROTTLE(logger, steady_clock, 2000, "Global localization: this spot looks like "
                             "another one: (%.2f, %.2f, %.0f deg) %.0f%% vs (%.2f, %.2f, %.0f deg) %.0f%% "
                             "of rays on walls. Searching again; drive a little to tell them apart.",
                             best.x, best.y, best.yaw / deg, 100.0 * best.hits,
                             rival->x, rival->y, rival->yaw / deg, 100.0 * rival->hits);
        return pose_estimate_;
    }

    geometry_msgs::msg::Pose pose;
    pose.position.x = best.x;  pose.position.y = best.y;
    pose.orientation = quaternionFromYaw(best.yaw);
    initialize(pose, odom);   // normal tracking from here; ends global mode
    RCLCPP_INFO(logger, "Global localization found (%.2f, %.2f, %.1f deg): %.0f%% of rays on walls, "
                "next best place %.0f%%. Search took %.0f ms (%zu positions x %d headings).",
                best.x, best.y, best.yaw / deg, 100.0 * best.hits, rival ? 100.0 * rival->hits : 0.0,
                ms, free_cells_.size(), n_yaw);
    return pose_estimate_;
}

geometry_msgs::msg::Pose ParticleFilter::computeEstimatePose(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    double x=0.0, y=0.0, cos_sum=0.0, sin_sum=0.0;

    // Use only the best ESTIMATE_TOP_FRACTION of particles (see particle_filter.hpp).
    std::vector<const nav2_msgs::msg::Particle*> best;
    best.reserve(cloud.particles.size());
    for (const auto& p : cloud.particles) best.push_back(&p);
    const size_t k = std::max<size_t>(1, static_cast<size_t>(best.size() * ESTIMATE_TOP_FRACTION));
    std::partial_sort(best.begin(), best.begin() + k, best.end(),
                      [](const auto* a, const auto* b) { return a->weight > b->weight; });
    best.resize(k);

    double w_sum = 0.0;
    for (const auto* p : best) w_sum += p->weight;
    if (w_sum <= 0.0) w_sum = 1.0;

    for (const auto* pp : best) {
        const auto& p = *pp;
        const double w = p.weight / w_sum;
        const double theta = yawFromQuaternion(p.pose.orientation);

        // TODO: calculate the weighted sum of the particles' pose
        // (void)x; (void)y; (void)cos_sum; (void)sin_sum; (void)w, (void)theta;
        x += w * p.pose.position.x;
        y += w * p.pose.position.y;

        cos_sum += w * std::cos(theta);
        sin_sum += w * std::sin(theta);
    }

    geometry_msgs::msg::Pose est;
    est.position.x = x;
    est.position.y = y;
    est.position.z = 0.0;

    const double mean_theta = std::atan2(sin_sum, cos_sum);
    est.orientation = quaternionFromYaw(mean_theta);

    return est;
}