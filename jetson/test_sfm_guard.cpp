// Two cameras one unit apart, looking along +Z. Exercise the compiled
// triangulation and bundle adjustment, not a copy of the guard predicate.
#include "initial/initial_sfm.h"
#include <cstdio>

static bool check(int front, bool guard) {
    GlobalSFM sfm;
    Eigen::Quaterniond q[2];
    Eigen::Vector3d t[2];
    std::vector<SFMFeature> tracks;
    std::map<int, Eigen::Vector3d> points;
    for (int i = 0; i < front + 3; ++i) {
        const double x = (i % 4 - 1.5) * 0.4;
        const double y = (i / 4 - 1.0) * 0.6;
        const double z = i < front ? 3.0 + i * 0.25 : (i == front ? 10000.0 : -4.0);
        SFMFeature f{};
        f.id = i;
        for (int camera = 0; camera < 2; ++camera)
            f.observation.emplace_back(camera, Eigen::Vector2d((x - camera) / z, y / z));
        tracks.push_back(f);
    }
    const bool ok = sfm.construct(2, q, t, 0, Eigen::Matrix3d::Identity(),
                                  Eigen::Vector3d::UnitX(), tracks, points, guard);
    if (guard && front < 10) return !ok && points.empty();
    if (!ok || static_cast<int>(points.size()) != front + (guard ? 0 : 3)) return false;
    for (int i = 0; i < front; ++i) {
        const auto it = points.find(i);
        if (it == points.end() || !it->second.allFinite() || it->second.z() <= 0) return false;
    }
    return true;
}

int main() {
    if (!check(10, true) || !check(9, true) || !check(10, false)) return 1;
    std::puts("SFM guard PASS");
}
