#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <utility>
#include <vector>

// Distance from every map cell to the nearest occupied cell, for scoring lidar rays by how close
// they end to a wall. Smoother than SensorModel (which only credits a ray ending within one cell
// of a wall), so a pose a few cm or degrees off still scores well. That is what global
// localization needs: its grid search only tries poses 5 cm and 3 deg apart.
//
// Like SensorModel, assumes the map's origin is not rotated.
class LikelihoodField
{
public:
    // Occupancy (0-100) at or above which a cell is a wall, and below which a known cell is free.
    static constexpr int8_t kOccupiedThreshold = 65;
    static constexpr int8_t kFreeThreshold = 25;

    // Computes the distance field; distances are capped at max_distance (m).
    void build(const nav_msgs::msg::OccupancyGrid& map, double max_distance);

    // Distance (m) from the world point to the nearest wall; max_distance outside the map.
    double distance(double x, double y) const;

    // Centers (world, m) of known-free cells at least min_clearance from any wall, inside the
    // bounding box of the map's walls. The box matters for maps saved with map_saver_cli's
    // default free_thresh (0.25): the unknown pixel value (205 = 0.196) is then below it, so
    // map_server loads all unknown space as free, and most "free" cells are outside the maze.
    std::vector<std::pair<double, double>> freeCells(double min_clearance) const;

    double resolution() const { return resolution_; }
    bool empty() const { return dist_.empty(); }

private:
    int width_{0};
    int height_{0};
    double resolution_{0.0};
    double origin_x_{0.0};
    double origin_y_{0.0};
    double max_distance_{0.0};
    // Bounding box of occupied cells (grid indices); empty if min > max.
    int wall_min_x_{0}, wall_max_x_{-1}, wall_min_y_{0}, wall_max_y_{-1};
    std::vector<float>  dist_;  // meters, row-major
    std::vector<int8_t> occ_;   // copy of the map's occupancy
};
