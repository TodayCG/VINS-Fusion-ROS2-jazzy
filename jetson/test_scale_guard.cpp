#include "../vins/src/estimator/scale_guard.h"
#include "../vins/src/estimator/bench_start.h"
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
        g.observe(i / 8., i < 20 ? .5 : high, 5, original, 10);
        assert(g.state() == State::Wait);
    }
    g.observe(5, 0, 5, original, 10);
    return g;
}

void held(const ScaleGuard &g, const std::string &reason) {
    assert(g.state() == State::Hold && !g.ready() && reason == g.reason());
}

void benchStart() {
    BenchStart s;
    const BenchStart::Vec a{0, 0, 9.81};
    const auto feed = [&](int from, int to) {
        for (int i = from; i <= to; ++i) s.observe(i / 128., a, {}, 9.81);
    };
    for (int i = 0; i < 200; ++i) s.observe(i / 128., a, {0, 0.02, 0}, 9.81);
    assert(!s.quiet());
    feed(200, 300);
    s.observe(301 / 128., {0.12, 0, 9.81}, {}, 9.81); // change of direction
    feed(302, 410);
    assert(!s.quiet());
    feed(420, 530); // gap
    s.observe(531 / 128., a, {NAN, 0, 0}, 9.81);
    feed(532, 642);
    s.observe(643 / 128., {0, 0, 10.1}, {}, 9.81);
    feed(644, 740);
    feed(730, 857); // backwards, then just under one second
    assert(!s.allows(10));
    feed(858, 858);
    assert(s.quiet() && !s.allows(729 / 128.) && s.allows(730 / 128.));
    s.observe(7, a, {1, 2, 3}, 9.81); // now motion is expected
    assert(s.allows(7));
    s = BenchStart{};
    assert(!s.allows(7));
}

void startupSolve() {
    ScaleGuard g;
    assert(g.solveBudget(.032, false) == .032);
    assert(g.solveBudget(.032, true) == .064);
    assert(g.solveBudget(.040, true) == .080);
    assert(g.solveBudget(.080, true) == .100);
    g.checkSolve(false, true, true, 6, 8); // Opt-out: preserve prior behaviour.
    g.checkSolve(true, true, false, 2, 8); // Normal early convergence.
    g.checkSolve(true, true, true, 8, 8); // Full iteration limit.
    assert(g.state() == State::Wait);
    g.checkSolve(true, true, true, 7, 8);
    held(g, "startup_solver_timeout");
    g.checkSolve(true, true, false, 2, 8);
    held(g, "startup_solver_timeout");
    assert(g.solveBudget(.040, true) == .040);
    g = startup();
    assert(g.ready() && g.solveBudget(.032, true) == .032);
    g.checkSolve(true, true, true, 6, 8);
    assert(g.ready());
    g.checkSolve(true, false, false, -1, 8);
    held(g, "solver");
}

int main() {
    BenchTurn turn;
    turn.observe(1., .03); turn.observe(1.005, .03); turn.observe(1.010, .03);
    turn.observe(1.015, .02); // quiet sample breaks the sequence
    turn.observe(1.020, .03); turn.observe(1.025, .03);
    turn.observe(1.100, .03); // gap, count this as a new first sample
    turn.observe(1.105, .03); turn.observe(1.110, .03);
    assert(!turn.edge());
    turn.observe(1.115, .03); turn.observe(1.120, .04);
    assert(turn.edge() && *turn.edge() == 1.115);

    benchStart();
    startupSolve();
    ScaleGuard pending;
    for (int i = 0; i <= 68; ++i) pending.observe(i / 8., .1, 1., original, 10, false);
    assert(pending.state() == State::Wait);
    pending.observe(69 / 8., .1, 1., original, 10, true);
    assert(pending.ready());
    // Meter-scale constraints on the initial SFM reference pair, not on poses.
    const double parallax = 10. / 460.;
    assert(!ScaleGuard::usableBaseline(.000720144, .1, parallax));
    assert(ScaleGuard::usableBaseline(.029839204, .1, parallax));
    assert(ScaleGuard::usableBaseline(.1 * parallax, .1, parallax));
    assert(!ScaleGuard::usableBaseline(.029, .1, 0));
    assert(!ScaleGuard::usableBaseline(std::numeric_limits<double>::infinity(), .1, parallax));

    auto g = startup(1.5);
    held(g, "startup_bias");
    g.observe(5.125, .01, 5, original, 10);
    held(g, "startup_bias");
    g = startup();
    assert(g.ready());
    g.observe(5.125, .01, 0.1, replaced, 10);
    g.observe(5.25, .01, 1, original, 10);
    assert(g.ready());
    for (int i = 43; i <= 45; ++i) {
        assert(g.ready());
        g.observe(i / 8., .01, 1, replaced, 10);
    }
    held(g, "track_loss");
    g = startup();
    for (int i = 41; i <= 43; ++i) g.observe(i / 8., .1, .1, original, 10);
    held(g, "shallow_depth");
    g = ScaleGuard{};
    for (int i = 0; i <= 2; ++i) g.observe(i / 8., .1, -1, {}, 0);
    held(g, "shallow_depth");
    for (double t : {4.5, 5., 5.201}) {
        g = startup();
        g.observe(t, .1, 1, original, 10);
        held(g, "source_time");
    }
    g = startup();
    g.observe(5.125, std::numeric_limits<double>::quiet_NaN(), 1, original, 10);
    held(g, "non_finite");
    g = ScaleGuard{};
    for (int i = 0; i <= 256; ++i) g.observe(i / 1000., .1, 1, original, 10);
    held(g, "source_rate");
    g = startup();
    // Even with the same IDs, a high seed share must eventually block.
    std::set<int> many;
    for (int i = 0; i < 60; ++i) many.insert(i);
    for (int i = 41; i <= 56; ++i) g.observe(i / 8., .1, 5, many, 20);
    assert(g.ready()); // 1/3, including freely solved tracks at exactly 5 m
    for (int i = 57; i <= 65; ++i) {
        assert(g.ready());
        g.observe(i / 8., .1, 2, many, 19); // not tied to the numerical seed
    }
    held(g, "weak_depth_support");
    g = startup();
    for (int i = 41; i <= 48; ++i) g.observe(i / 8., .1, 2, original, 9);
    g.observe(49 / 8., .1, 2, original, 10);
    assert(g.ready()); // recovery resets the duration
    for (int i = 50; i <= 58; ++i) g.observe(i / 8., .1, 2, original, 9);
    held(g, "weak_depth_support");
    g = ScaleGuard{};
    for (int i = 0; i <= 40; ++i) g.observe(i / 8., .1, 2, original, i < 39 ? 10 : 9);
    assert(g.state() == State::Wait);
    g.observe(41 / 8., .1, 2, original, 10);
    assert(g.ready());
    g.observe(42 / 8., .1, 2, original, 11);
    held(g, "invalid_support");
    g = startup();
    g.hold("solver");
    g.hold("startup_bias");
    held(g, "solver");
}
