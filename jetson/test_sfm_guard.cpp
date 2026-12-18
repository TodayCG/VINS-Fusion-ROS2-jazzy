// Two cameras one unit apart, looking along +Z. Exercise the compiled
// triangulation and bundle adjustment, not a copy of the guard predicate.
#include "estimator/estimator.h"
#include "initial/initial_sfm.h"
#include "initial/initial_depth.h"
#include <cstdlib>
#include <cstring>
#include <new>
#include "initial/initial_parallax.h"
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

static bool checkParallax() {
    using namespace Eigen;
    using initial_parallax::medianChange;
    const Matrix3d extrinsic = AngleAxisd(1.1, Vector3d::UnitZ()).toRotationMatrix();
    const Matrix3d body = AngleAxisd(0.18, Vector3d::UnitY()).toRotationMatrix();
    std::vector<std::pair<Vector3d, Vector3d>> matches;
    if (std::isfinite(medianChange(matches, body, extrinsic))) return false;
    for (int i = 0; i < 24; ++i) {
        const Vector3d ray((i % 6 - 2.5) / 10., (i / 6 - 1.5) / 10., 1.);
        const Vector3d current = extrinsic.transpose() * body.transpose() * extrinsic * ray;
        matches.emplace_back(ray, current / current.z());
    }
    // A large raw turn is not a useful translation. Half the tracks moving
    // independently is still insufficient; require a strict majority.
    if (!(medianChange(matches, Matrix3d::Identity(), extrinsic) * 460 > 30)) return false;
    if (!(medianChange(matches, body, extrinsic) < 1e-12)) return false;
    for (int i = 0; i < 12; ++i) matches[i].second.x() += 0.10;
    if (!(medianChange(matches, body, extrinsic) < 1e-12)) return false;
    matches[12].second.x() += 0.10;
    if (!(medianChange(matches, body, extrinsic) * 460 > 10)) return false;
    matches.back().first.setZero();
    if (std::isfinite(medianChange(matches, body, extrinsic))) return false;
    matches.back().first = Vector3d(NAN, 0., 1.);
    return !std::isfinite(medianChange(matches, body, extrinsic));
}

static bool checkFreshEstimator() {
    // Simulate reuse of non-zero storage; do not rely on incidental stack contents.
    alignas(Estimator) unsigned char storage[sizeof(Estimator)];
    std::memset(storage, 0xa5, sizeof(storage));
    auto *estimator = new (storage) Estimator;
    estimator->clearState();
    bool empty = estimator->last_marginalization_info == nullptr;
    for (auto *edge : estimator->pre_integrations) empty = empty && edge == nullptr;
    estimator->~Estimator();
    return empty;
}

static bool checkSeeds() {
    using namespace Eigen;
    const Quaterniond q[] = {Quaterniond::Identity(), Quaterniond(AngleAxisd(0.7, Vector3d::UnitY()))};
    const Vector3d c[] = {Vector3d::Zero(), Vector3d(4., 1., -2.)};
    std::map<int, Vector3d> points;
    points[42] = c[1] + q[1] * Vector3d(3., 2., 4.);
    points[2] = Vector3d(0., 0., -4.);
    points[4] = Vector3d(0., 0., NAN);
    points[6] = Vector3d(0., 0., 0.2);
    points[8] = Vector3d(0., 0., 3.);
    std::list<FeaturePerId> tracks{{42, 1}, {2, 0}, {3, 0}, {4, 0}, {6, 0}, {8, 2}};
    for (auto &f : tracks) f.solve_flag = 1;
    if (initial_depth::seed(tracks, points, q, c, 2, 0.5, 0.1, 5.) != 1) return false;
    for (const auto &f : tracks) {
        const double expected = f.feature_id == 42 ? 2. : 5.;
        if (f.solve_flag != 0 || !(std::abs(f.estimated_depth - expected) < 1e-12)) return false;
    }
    return true;
}

static bool checkImuBoundary() {
    Estimator e;
    using Sample = std::pair<double, Eigen::Vector3d>;
    std::vector<Sample> acc, gyr;
    for (double t : {1., 2., 3.}) {
        e.accBuf.emplace(t, Eigen::Vector3d::Constant(2 * t));
        e.gyrBuf.emplace(t, Eigen::Vector3d::Constant(-t));
    }
    auto interval = [&](double from, double to, size_t n) {
        acc.clear(); gyr.clear();
        if (!e.getIMUInterval(from, to, acc, gyr) || acc.size() != n || gyr.size() != n) return false;
        if (acc.back().first != to || gyr.back().first != to ||
            !acc.back().second.isConstant(2 * to) || !gyr.back().second.isConstant(-to)) return false;
        e.first_imu = true;
        e.acc_0 = acc.back().second;
        e.gyr_0 = gyr.back().second;
        return true;
    };
    if (!interval(0., 1.25, 2) || e.accBuf.front().first != 2.) return false;
    if (!interval(1.25, 1.5, 1) || !interval(1.5, 2., 1)) return false;
    if (e.getIMUInterval(2., 2., acc, gyr) || e.getIMUInterval(2., 1.9, acc, gyr)) return false;
    return interval(2., 2.5, 1) && e.gyrBuf.front().first == 3.;
}

int main() {
    for (const char *name : {"VINS_HOLD_WEAK_DEPTH", "VINS_GUARD_DEPTH", "VINS_GUARD_SCALE", "VINS_METRIC_GUARD"})
        if (setenv(name, "1", 1)) return 1;
    USE_IMU = 1;
    STEREO = ESTIMATE_TD = ESTIMATE_EXTRINSIC = 0;
    if (!checkSeeds() || !checkImuBoundary()) return 1;
    std::puts("SFM depth seeds and IMU boundaries PASS");
    if (!checkFreshEstimator()) return 1;
    std::puts("Estimator construction PASS");
    if (!checkParallax()) return 1;
    std::puts("Rotation-compensated parallax PASS");
    if (!check(10, true) || !check(9, true) || !check(10, false)) return 1;
    std::puts("SFM guard PASS");
}
