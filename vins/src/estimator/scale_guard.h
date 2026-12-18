#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>
#include <set>
#include <utility>
#include <vector>

// DCW2 ground experiments only. This screens for missing scale support;
// passing the screen does not establish metric accuracy. No pose corrections.
class ScaleGuard {
public:
    enum class State { Wait, Ready, Hold };
    State state() const { return state_; }
    bool ready() const { return state_ == State::Ready; }
    const char *reason() const { return reason_; }
    const char *label() const {
        return ready() ? "READY" : state_ == State::Wait ? "WAIT" : "HOLD";
    }

    void hold(const char *why) {
        if (state_ == State::Hold) return;
        state_ = State::Hold;
        reason_ = why;
    }

    // Startup scale depends on the complete pre-publication trajectory.
    // Give these solves headroom for scheduling jitter, never online solves.
    double solveBudget(double online, bool refine) const {
        if (!refine || state_ != State::Wait) return online;
        return std::min(2.0 * online, 0.1);
    }

    // Ceres can report a usable partial solution on timeout. Accept normal
    // convergence and the full iteration budget, but never release a scale
    // built from a time-truncated startup solve.
    void checkSolve(bool refine, bool usable, bool no_convergence, int last, int limit) {
        if (!usable) return hold("solver");
        if (refine && state_ == State::Wait && no_convergence && last < limit)
            hold("startup_solver_timeout");
    }

    // DCW2 bench sanity check: at the nearest accepted depth even a
    // transverse shift should provide about one keyframe of parallax.
    // A retry is preferable to using a near-zero positive alignment scale.
    static bool usableBaseline(double metres, double nearest, double parallax) {
        return std::isfinite(metres) && std::isfinite(parallax) && parallax > 0 &&
               metres >= nearest * parallax;
    }

    // Depth is
    // measured before rejection; IDs must also survive the window slide.
    void observe(double stamp, double bias, double depth, std::set<int> ids, size_t solved,
                 bool aligned = true) {
        if (state_ == State::Hold) return;
        if (!std::isfinite(stamp) || !std::isfinite(bias) || !std::isfinite(depth))
            return hold("non_finite");
        if (!history_.empty()) {
            const double dt = stamp - history_.back().first;
            if (dt <= 0 || dt > 0.2) return hold("source_time");
        } else {
            first_ = stamp;
        }
        if (sustained(shallow_, depth <= 0.1, stamp)) return hold("shallow_depth");
        while (history_.size() > 1 && history_[1].first <= stamp - 1.0)
            history_.pop_front();
        if (!history_.empty() && history_.front().first <= stamp - 1.0) {
            int shared = 0;
            for (int id : ids) {
                if (history_.front().second.count(id) && ++shared >= 10) break;
            }
            if (sustained(low_, shared < 10, stamp)) return hold("track_loss");
        }
        // High overlap alone can be supplied by a slowly changing set of
        // unmeasured seeds. Count freely optimized depths, including those
        // carried through a later stationary interval. No distance band test.
        if (solved > ids.size()) return hold("invalid_support");
        const bool weak = solved < 10 || solved * 3 < ids.size();
        if (!weak) weak_since_.reset();
        else if (!weak_since_) weak_since_ = stamp;
        else if (stamp - *weak_since_ >= 1.0) return hold("weak_depth_support");
        // Bound storage even for a malformed stream of tiny positive steps.
        if (history_.size() >= 256) return hold("source_rate");
        history_.emplace_back(stamp, std::move(ids));
        if (ready()) return;
        if (stamp - first_ < 5.0) {
            biases_.push_back(bias);
            return;
        }
        std::sort(biases_.begin(), biases_.end());
        const size_t n = biases_.size();
        if ((biases_[(n - 1) / 2] + biases_[n / 2]) / 2.0 >= 1.0)
            return hold("startup_bias");
        if (weak || !aligned) return; // do not release startup in the grace interval
        state_ = State::Ready;
        reason_ = "screen_passed";
    }

private:
    static bool sustained(std::optional<double> &since, bool bad, double now) {
        if (!bad) since.reset();
        else if (!since) since = now;
        return since && now - *since >= 0.2;
    }
    State state_ = State::Wait;
    const char *reason_ = "startup";
    std::optional<double> low_, shallow_, weak_since_;
    double first_ = 0;
    std::vector<double> biases_;
    std::deque<std::pair<double, std::set<int>>> history_;
};
