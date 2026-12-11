#include "common/likelihood_field.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

void LikelihoodField::build(const nav_msgs::msg::OccupancyGrid& map, double max_distance)
{
    width_        = static_cast<int>(map.info.width);
    height_       = static_cast<int>(map.info.height);
    resolution_   = map.info.resolution;
    origin_x_     = map.info.origin.position.x;
    origin_y_     = map.info.origin.position.y;
    max_distance_ = max_distance;
    occ_.assign(map.data.begin(), map.data.end());

    // Two-pass chamfer distance transform, in cells (1 for edges, sqrt(2) for diagonals;
    // within ~8% of the true Euclidean distance, plenty for scoring rays).
    const float inf = std::numeric_limits<float>::max() / 4.0f;
    const float diag = static_cast<float>(std::sqrt(2.0));
    std::vector<float> d(static_cast<size_t>(width_) * height_, inf);
    wall_min_x_ = width_;  wall_max_x_ = -1;
    wall_min_y_ = height_; wall_max_y_ = -1;
    for (size_t i = 0; i < d.size(); ++i) {
        if (occ_[i] >= kOccupiedThreshold) {
            d[i] = 0.0f;
            const int x = static_cast<int>(i % width_), y = static_cast<int>(i / width_);
            wall_min_x_ = std::min(wall_min_x_, x);  wall_max_x_ = std::max(wall_max_x_, x);
            wall_min_y_ = std::min(wall_min_y_, y);  wall_max_y_ = std::max(wall_max_y_, y);
        }
    }
    auto at = [&](int x, int y) -> float& { return d[static_cast<size_t>(y) * width_ + x]; };

    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            float v = at(x, y);
            if (x > 0)                    v = std::min(v, at(x - 1, y) + 1.0f);
            if (y > 0)                    v = std::min(v, at(x, y - 1) + 1.0f);
            if (x > 0 && y > 0)           v = std::min(v, at(x - 1, y - 1) + diag);
            if (x < width_ - 1 && y > 0)  v = std::min(v, at(x + 1, y - 1) + diag);
            at(x, y) = v;
        }
    }
    for (int y = height_ - 1; y >= 0; --y) {
        for (int x = width_ - 1; x >= 0; --x) {
            float v = at(x, y);
            if (x < width_ - 1)                    v = std::min(v, at(x + 1, y) + 1.0f);
            if (y < height_ - 1)                   v = std::min(v, at(x, y + 1) + 1.0f);
            if (x < width_ - 1 && y < height_ - 1) v = std::min(v, at(x + 1, y + 1) + diag);
            if (x > 0 && y < height_ - 1)          v = std::min(v, at(x - 1, y + 1) + diag);
            at(x, y) = v;
        }
    }

    dist_.resize(d.size());
    const float cap = static_cast<float>(max_distance_);
    for (size_t i = 0; i < d.size(); ++i) {
        dist_[i] = std::min(d[i] * static_cast<float>(resolution_), cap);
    }
}

double LikelihoodField::distance(double x, double y) const
{
    const int gx = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    const int gy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    if (gx < 0 || gy < 0 || gx >= width_ || gy >= height_) return max_distance_;
    return dist_[static_cast<size_t>(gy) * width_ + gx];
}

std::vector<std::pair<double, double>> LikelihoodField::freeCells(double min_clearance) const
{
    std::vector<std::pair<double, double>> cells;
    for (int y = wall_min_y_; y <= wall_max_y_; ++y) {
        for (int x = wall_min_x_; x <= wall_max_x_; ++x) {
            const size_t i = static_cast<size_t>(y) * width_ + x;
            if (occ_[i] < 0 || occ_[i] >= kFreeThreshold) continue;   // unknown or not free
            if (dist_[i] < min_clearance) continue;                    // too close to a wall
            cells.emplace_back(origin_x_ + (x + 0.5) * resolution_,
                               origin_y_ + (y + 0.5) * resolution_);
        }
    }
    return cells;
}
