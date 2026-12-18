#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace initial_parallax {
// Rotate the current bearings into the reference camera before comparing.
// Use the lower median: a minority of moving points cannot pass the gate.
// The chord length is in the same small-angle units as weakBearingChange.
inline double medianChange(
    const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> &matches,
    const Eigen::Matrix3d &body_delta, const Eigen::Matrix3d &camera_to_body)
{
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    if (matches.empty()) return invalid;
    const Eigen::Matrix3d camera_delta = camera_to_body.transpose() * body_delta * camera_to_body;
    std::vector<double> changes;
    changes.reserve(matches.size());
    for (const auto &match : matches) {
        if (!(match.first.z() > 0 && match.second.z() > 0)) return invalid;
        const double change = (match.first.normalized() - camera_delta * match.second.normalized()).norm();
        if (!std::isfinite(change)) return invalid;
        changes.push_back(change);
    }
    auto mid = changes.begin() + (changes.size() - 1) / 2;
    std::nth_element(changes.begin(), mid, changes.end());
    return *mid;
}
} // namespace initial_parallax
