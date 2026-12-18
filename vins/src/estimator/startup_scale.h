#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// One-shot, BEFORE publication. Compare motion of the camera centre with
// the IMU-integrated motion of that same point, not with the IMU origin.
// The fit never sees a reference distance, a bag timestamp or an endpoint.
class StartupScale {
    using Vec = Eigen::Vector3d;
    using Mat = Eigen::Matrix3d;
    struct Sample { double t; Vec camera, inertial; };
    std::vector<Sample> samples_;
    Mat rotation_ = Mat::Identity();
    Vec position_ = Vec::Zero(), velocity_ = Vec::Zero();
    double start_ = 0, elapsed_ = 0;
    bool valid_ = true, started_ = false;

    // A centred difference cancels position and constant velocity even on
    // non-uniform frame intervals. Removing the mean below cancels gravity.
    Vec acceleration(size_t i, size_t k, Vec Sample::*field) const {
        const auto &a = samples_[i-k], &b = samples_[i], &c = samples_[i+k];
        return (2.0 / (c.t - a.t)) * ((c.*field - b.*field) / (c.t - b.t) -
                                      (b.*field - a.*field) / (b.t - a.t));
    }
public:
    bool checked = false, adjusted = false;
    bool collecting() const { return !checked && !samples_.empty(); }
    void integrate(double dt, const Vec &a0, const Vec &w0, const Vec &a1, const Vec &w1) {
        if (!collecting()) return;
        if (!(dt > 0 && dt <= .020) || !a0.allFinite() || !a1.allFinite() ||
            !w0.allFinite() || !w1.allFinite()) { valid_ = false; return; }
        const Vec turn = .5 * dt * (w0 + w1);
        const Vec left = rotation_ * a0;
        if (turn.norm() > 1e-12)
            rotation_ *= Eigen::AngleAxisd(turn.norm(), turn.normalized()).toRotationMatrix();
        const Vec dv = .5 * dt * (left + rotation_ * a1);
        position_ += dt * (velocity_ + .5 * dv);
        velocity_ += dv;
        elapsed_ += dt;
    }
    // Let the five-second bias check settle, plus one second of track
    // history. Then make a single fit from the next five seconds.
    bool sample(double t, const Vec &p, const Mat &r, const Vec &arm) {
        if (checked) return false;
        if (!started_) { start_ = t; started_ = true; }
        if (t - start_ < 6.) return false;
        if (samples_.empty()) rotation_ = r;
        else if (!(t > samples_.back().t && t - samples_.back().t <= .2) ||
                 std::abs(t - samples_.front().t - elapsed_) > 1e-4) valid_ = false;
        if (samples_.size() >= 256 || !std::isfinite(t) || !p.allFinite() || !r.allFinite()) {
            valid_ = false; return true;
        }
        samples_.push_back({t, p + r * arm, position_ + rotation_ * arm});
        return t - samples_.front().t >= 5.;
    }
    struct Fit {
        double factor = 0, correlation = 1, rms = 0, scatter = 0;
        bool needsUpdate() const {
            return factor > 0 && std::abs(1./factor - 1.) > scatter;
        }
    };
    Fit fit() const {
        if (!valid_ || samples_.size() < 40 || samples_.back().t - samples_.front().t < 5.) return {};
        Fit fit;
        std::array<double,3> ratios{};
        // Model visual acceleration as noisy observations of the smoothed
        // inertial reference: x = y / scale + noise. Fit 1/scale by least
        // squares. Require agreement at three spans (~0.27-0.54 s).
        for (size_t j = 0; j < ratios.size(); ++j) {
            const size_t k = 4 + 2*j;
            Vec meanX = Vec::Zero(), meanY = Vec::Zero();
            double xx = 0, xy = 0, yy = 0;
            for (size_t i = k; i+k < samples_.size(); ++i) {
                const Vec x = acceleration(i,k,&Sample::camera);
                const Vec y = acceleration(i,k,&Sample::inertial);
                const Vec dx = x - meanX, dy = y - meanY;
                meanX += dx / double(i-k+1); meanY += dy / double(i-k+1);
                xx += dx.dot(x-meanX); xy += dx.dot(y-meanY); yy += dy.dot(y-meanY);
            }
            if (!(xx > 0 && yy > 0)) return {};
            const double corr = xy / std::sqrt(xx*yy);
            const double rms = std::sqrt(yy / (samples_.size()-2*k));
            if (!(corr >= .90 && rms >= .05) || !std::isfinite(rms)) return {};
            fit.correlation = std::min(fit.correlation, corr);
            fit.rms = std::max(fit.rms, rms);
            ratios[j] = yy / xy;
            // Avoid throwing away the marginal prior when unity is within
            // the slope noise. These differences overlap, so this is a
            // heuristic noise floor, NOT a statistical confidence interval.
            const double residual = std::max(0., xx - xy*xy/yy);
            const double scatter = std::sqrt(residual / yy / (samples_.size()-2*k-2));
            fit.scatter = std::max(fit.scatter, scatter);
        }
        std::sort(ratios.begin(), ratios.end());
        if (!(ratios[0] >= 2./3 && ratios[2] <= 1.5 && ratios[2] <= 1.15*ratios[0])) return {};
        fit.factor = ratios[1];
        return fit;
    }
};
