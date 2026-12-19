#pragma once

#include <array>
#include <cmath>
#include <optional>

// DCW2 bench only. Require a quiet IMU interval before accepting an
// initialization window. Inertial readings alone cannot prove zero velocity.
class BenchStart {
public:
    using Vec = std::array<double, 3>;
    void observe(double stamp, const Vec &acc, const Vec &gyro, double gravity) {
        if (quiet_) return;
        const double rate = norm(gyro), magnitude = norm(acc);
        if (!std::isfinite(stamp) || !std::isfinite(rate) || !std::isfinite(magnitude) ||
            !std::isfinite(gravity) || gravity <= 0 || rate > 0.01 ||
            std::abs(magnitude - gravity) > 0.15) {
            first_.reset();
            return;
        }
        // About 200 Hz. Do not bridge a gap or add disjoint quiet periods.
        if (!first_ || stamp <= last_ || stamp - last_ > 0.020 ||
            norm({acc[0] - ref_[0], acc[1] - ref_[1], acc[2] - ref_[2]}) > 0.10) {
            first_ = stamp;
            ref_ = acc;
        }
        last_ = stamp;
        quiet_ = stamp - *first_ >= 1.0;
    }

    bool quiet() const { return quiet_; }
    bool allows(double oldest_imu_time) const {
        return quiet_ && std::isfinite(oldest_imu_time) && oldest_imu_time >= *first_;
    }

private:
    static double norm(const Vec &v) { return std::hypot(v[0], v[1], v[2]); }
    Vec ref_{};
    std::optional<double> first_;
    double last_ = 0;
    bool quiet_ = false;
};

// Startup only: qualify the beginning of a deliberate tilt from IMU source
// time, not the arrival order of the camera and IMU callbacks.
class BenchTurn {
public:
    void observe(double stamp, double rate) {
        if (edge_) return;
        if (!std::isfinite(stamp) || !std::isfinite(rate) || rate <= .02) {
            consecutive_ = 0;
            return;
        }
        if (stamp <= last_ || stamp-last_ > .020) consecutive_ = 0;
        last_ = stamp;
        if (++consecutive_ == 4) edge_ = stamp;
    }
    std::optional<double> edge() const { return edge_; }
private:
    int consecutive_ = 0;
    double last_ = 0;
    std::optional<double> edge_;
};
