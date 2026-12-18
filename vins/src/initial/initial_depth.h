#pragma once

#include "../estimator/feature_manager.h"
#include <cmath>
#include <map>

namespace initial_depth {
// Match by feature ID, not by list order: SFM can reject a subset of points.
// A seed is not evidence that the joint optimizer solved the feature.
inline int seed(std::list<FeaturePerId> &tracks, const std::map<int, Eigen::Vector3d> &points,
                const Eigen::Quaterniond *camera_to_world, const Eigen::Vector3d *centres,
                int frames, double metres_per_unit, double minimum, double fallback)
{
    int seeded = 0;
    for (auto &track : tracks) {
        const int k = track.start_frame;
        const auto it = points.find(track.feature_id);
        track.solve_flag = 0;
        track.estimated_depth = fallback;
        if (it == points.end() || k < 0 || k >= frames) continue;
        // The anchor bearing is (x,y,1); use camera Z, not Euclidean range.
        const double z = metres_per_unit * (camera_to_world[k].inverse() * (it->second - centres[k])).z();
        if (!std::isfinite(z) || z <= minimum) continue;
        track.estimated_depth = z;
        ++seeded;
    }
    return seeded;
}
} // namespace initial_depth
