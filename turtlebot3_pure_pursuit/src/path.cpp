#include "path.h"
#include <limits>
#include <algorithm>

WayPoint Path::findClosestPoint(const Eigen::Vector3d& pose, std::vector<WayPoint>::size_type start_id) {
    // Ensure start_id is within valid range
    if (start_id >= waypoints_.size()) {
        throw std::out_of_range("start_id is out of bounds");
    }

    // Use size_type for max_id
    std::vector<WayPoint>::size_type max_id = std::min(start_id + 10, waypoints_.size() - 1);
    double min_dist = std::numeric_limits<double>::max();
    WayPoint closest_point;

    for (std::vector<WayPoint>::size_type i = start_id; i <= max_id; ++i) {
        double dist = (waypoints_[i].position - pose.head<2>()).norm();
        if (dist < min_dist) {
            min_dist = dist;
            closest_point = waypoints_[i];
        }
    }

    return closest_point;
}

WayPoint Path::findNextPoint(const WayPoint& closest_point, double distance) {
    double srch_dist = 0.0;

    // Use size_type for the index
    for (std::vector<WayPoint>::size_type i = closest_point.id; i < waypoints_.size() - 1; ++i) {
        srch_dist += seg_dists_[i];

        if (srch_dist < distance) {
            continue;
        } else {
            return waypoints_[i + 1];
        }
    }

    return waypoints_.back(); // Return the last waypoint if no suitable next point is found
}