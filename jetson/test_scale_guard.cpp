#include "../vins/src/estimator/scale_guard.h"
#include <cassert>
#include <limits>
#include <string>

using State = ScaleGuard::State;
const std::set<int> original{0,1,2,3,4,5,6,7,8,9};
const std::set<int> replaced{10,11,12,13,14,15,16,17,18,19};

// 8 Hz keeps the test boundaries exactly representable. The sample at
// +5 s must not enter the median (even number of measurements).
ScaleGuard startup(double high = 1.3) {
    ScaleGuard g;
    for (int i = 0; i < 40; ++i) {
        g.observe(i / 8., i < 20 ? .5 : high, 5, original);
        assert(g.state() == State::Wait);
    }
    g.observe(5, 0, 5, original);
    return g;
}

void held(const ScaleGuard &g, const std::string &reason) {
    assert(g.state() == State::Hold && !g.ready() && reason == g.reason());
}

int main() {
    auto g = startup(1.5);
    held(g, "startup_bias");
    g.observe(5.125, .01, 5, original);
    held(g, "startup_bias");
    g = startup();
    assert(g.ready());
    g.observe(5.125, .01, 0.1, replaced);
    g.observe(5.25, .01, 1, original);
    assert(g.ready());
    for (int i = 43; i <= 45; ++i) {
        assert(g.ready());
        g.observe(i / 8., .01, 1, replaced);
    }
    held(g, "track_loss");
    g = startup();
    for (int i = 41; i <= 43; ++i) g.observe(i / 8., .1, .1, original);
    held(g, "shallow_depth");
    g = ScaleGuard{};
    for (int i = 0; i <= 2; ++i) g.observe(i / 8., .1, -1, {});
    held(g, "shallow_depth");
    for (double t : {4.5, 5., 5.201}) {
        g = startup();
        g.observe(t, .1, 1, original);
        held(g, "source_time");
    }
    g = startup();
    g.observe(5.125, std::numeric_limits<double>::quiet_NaN(), 1, original);
    held(g, "non_finite");
    g = ScaleGuard{};
    for (int i = 0; i <= 256; ++i) g.observe(i / 1000., .1, 1, original);
    held(g, "source_rate");
    g = startup();
    g.hold("solver");
    g.hold("startup_bias");
    held(g, "solver");
}
