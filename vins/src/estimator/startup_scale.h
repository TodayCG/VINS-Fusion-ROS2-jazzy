#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// One-shot, BEFORE publication. Compare motion of the camera centre with
// the IMU-integrated motion of that same point, not with the IMU origin.
// The fit never sees a reference distance, a bag timestamp or an endpoint.
class StartupScaleWindow {
    using Vec = Eigen::Vector3d;
    using Mat = Eigen::Matrix3d;
    struct Sample { double t; Vec camera, inertial; };
    std::vector<Sample> samples_;
    Mat rotation_ = Mat::Identity();
    Vec position_ = Vec::Zero(), velocity_ = Vec::Zero();
    double elapsed_ = 0;
    bool valid_ = true;

    // A centred difference cancels position and constant velocity even on
    // non-uniform frame intervals. Removing the mean below cancels gravity.
    Vec acceleration(size_t i, size_t k, Vec Sample::*field) const {
        const auto &a = samples_[i-k], &b = samples_[i], &c = samples_[i+k];
        return (2.0 / (c.t - a.t)) * ((c.*field - b.*field) / (c.t - b.t) -
                                      (b.*field - a.*field) / (b.t - a.t));
    }
public:
    bool valid() const { return valid_; }
    double begin() const { return samples_.empty() ? 0 : samples_.front().t; }
    void integrate(double dt, const Vec &a0, const Vec &w0, const Vec &a1, const Vec &w1) {
        if (samples_.empty() || !valid_) return;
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
    bool sample(double t, const Vec &p, const Mat &r, const Vec &arm) {
        if (samples_.empty()) rotation_ = r;
        else if (!(t > samples_.back().t && t - samples_.back().t <= .2) ||
                 std::abs(t - samples_.front().t - elapsed_) > 1e-4) valid_ = false;
        if (!valid_ || samples_.size() >= 256 || !std::isfinite(t) || !p.allFinite() || !r.allFinite() || !arm.allFinite()) {
            valid_ = false; return true;
        }
        samples_.push_back({t, p + r * arm, position_ + rotation_ * arm});
        return t - samples_.front().t >= 5.;
    }
    // Update only edges whose two original endpoints are still in the same
    // solve. A marginalized frame must never be replaced by its neighbour.
    // Translation is in the previous body basis; no absolute pose is reset.
    struct Edge { Vec step; Mat turn; };
    void revise(std::vector<Edge> &edges, const double *times, const Vec *pos,
                const Mat *rot, int count, const Vec &arm) {
        if (samples_.size()<2 || edges.size()+1!=samples_.size()) return;
        for (int k=1;k<count;++k) {
            const auto it=std::lower_bound(samples_.begin(),samples_.end(),times[k],
                [](const Sample &s,double t){return s.t<t;});
            if (it==samples_.end() || it==samples_.begin() || it->t!=times[k] ||
                (it-1)->t!=times[k-1]) continue;
            auto &edge=edges[it-samples_.begin()-1];
            edge.step=rot[k-1].transpose()*(pos[k]+rot[k]*arm-pos[k-1]-rot[k-1]*arm);
            edge.turn=rot[k-1].transpose()*rot[k];
        }
    }
    void compose(const std::vector<Edge> &edges, Mat rotation) {
        if (edges.size()+1!=samples_.size()) { valid_=false; return; }
        for (size_t i=0;i<edges.size();++i) {
            samples_[i+1].camera=samples_[i].camera+rotation*edges[i].step;
            rotation=(rotation*edges[i].turn).eval();
        }
    }
    // Retain a full five seconds; a constant offset/velocity cancels in
    // acceleration(). Keep the elapsed-time check relative to the new front.
    void advance() {
        const double first = begin();
        const auto next = std::lower_bound(samples_.begin(), samples_.end(), first + .5,
            [](const Sample &s, double t) { return s.t < t; });
        samples_.erase(samples_.begin(), next);
        elapsed_ -= begin() - first;
    }
    struct Fit {
        double factor = 0, correlation = 1, rms = 0, scatter = 0;
        bool weakMotion = false;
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
            if (!std::isfinite(xx) || !std::isfinite(xy) || !std::isfinite(yy) || yy < 0) return {};
            const double rms = std::sqrt(yy / (samples_.size()-2*k));
            // Low excitation is retryable. A disagreement on any excited
            // span is not, even if another span has too little motion.
            if (rms < .05) { fit.weakMotion = true; continue; }
            if (!(xx > 0)) return {};
            const double corr = xy / std::sqrt(xx*yy);
            if (!(corr >= .90) || !std::isfinite(corr)) return {};
            fit.correlation = std::min(fit.correlation, corr);
            fit.rms = std::max(fit.rms, rms);
            ratios[j] = yy / xy;
            if (!(ratios[j] >= 2./3 && ratios[j] <= 1.5)) return {};
            // Avoid throwing away the marginal prior when unity is within
            // the slope noise. These differences overlap, so this is a
            // heuristic noise floor, NOT a statistical confidence interval.
            const double residual = std::max(0., xx - xy*xy/yy);
            const double scatter = std::sqrt(residual / yy / (samples_.size()-2*k-2));
            fit.scatter = std::max(fit.scatter, scatter);
        }
        if (fit.weakMotion) return fit;
        std::sort(ratios.begin(), ratios.end());
        if (!(ratios[0] >= 2./3 && ratios[2] <= 1.5 && ratios[2] <= 1.15*ratios[0])) return {};
        fit.factor = ratios[1];
        return fit;
    }
};

// Keep the original 6..11 s fit as the first choice. Only when it lacks
// excitation, try 5..10 s, then the initial 0..5 s burst. All three
// decisions still take place after the bias screen. Never retry a conflict
// or use the fitted scale or a known distance to select a window.
class StartupScale {
    using Vec = Eigen::Vector3d;
    using Mat = Eigen::Matrix3d;
    StartupScaleWindow primary_, earlier_, burst_;
    bool started_ = false, earlierFull_ = false, burstFull_ = false, waiting_ = false;
    double start_ = 0, selected_ = 0;
    StartupScaleWindow::Fit result_{};
    std::vector<StartupScaleWindow::Edge> edges_;
    Mat burstRotation_ = Mat::Identity();
public:
    using Fit = StartupScaleWindow::Fit;
    bool checked = false, adjusted = false;
    Fit fit() const { return result_; }
    double windowStart() const { return selected_; }
    bool waiting() const { return waiting_; }
    void revise(const double *times, const Vec *pos, const Mat *rot, int count, const Vec &arm) {
        if (!checked && !waiting_ && !edges_.empty())
            burst_.revise(edges_,times,pos,rot,count,arm);
    }
    void integrate(double dt, const Vec &a0, const Vec &w0, const Vec &a1, const Vec &w1) {
        if (checked) return;
        if (!burstFull_) burst_.integrate(dt, a0, w0, a1, w1);
        if (!earlierFull_) earlier_.integrate(dt, a0, w0, a1, w1);
        primary_.integrate(dt, a0, w0, a1, w1);
    }
    bool sample(double t, const Vec &p, const Mat &r, const Vec &arm,
                const Vec *previousP = nullptr, const Mat *previousR = nullptr) {
        if (checked) return false;
        if (!started_) { start_ = t; started_ = true; }
        const double age = t - start_;
        if (!std::isfinite(age) || age < 0 || age >= 20.) return true;
        if (!burstFull_) {
            if (previousP && previousR) {
                if (age==0.) burstRotation_=r;
                else edges_.push_back({previousR->transpose()*(p+r*arm-*previousP-*previousR*arm),
                                       previousR->transpose()*r});
            }
            burstFull_=burst_.sample(t,p,r,arm);
        }
        if (!burst_.valid()) return true;
        if (age < 5.) return false;
        if (!earlierFull_) earlierFull_ = earlier_.sample(t, p, r, arm);
        if (!earlier_.valid()) return true;
        if (age < 6. || !primary_.sample(t, p, r, arm)) return false;
        selected_ = primary_.begin();
        result_ = primary_.fit();
        if (!result_.weakMotion) return true;
        if (!waiting_) {
            selected_ = earlier_.begin();
            result_ = earlier_.fit();
            if (!result_.weakMotion) return true;
            selected_ = burst_.begin();
            if (!edges_.empty()) burst_.compose(edges_,burstRotation_);
            result_ = burst_.fit();
            if (!result_.weakMotion) return true;
        }
        waiting_ = true;
        primary_.advance();
        return false;
    }
};
