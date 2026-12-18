#include "../vins/src/estimator/startup_scale.h"
#include <cassert>
#include <cmath>

using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;

// Sample a camera turning about a moving IMU. The generated trajectory has
// constant unknown speed, gravity, an offset sensor and non-uniform frames.
StartupScale::Fit simulate(double gain, bool still = false, bool gap = false,
                           bool reversed = false, bool bad = false) {
    StartupScale s;
    const Vec arm(.035, .012, .039), w(0,0,still ? 0. : .7);
    auto rotation = [&](double t) -> Mat {
        return Eigen::AngleAxisd(t*w.z(), Vec::UnitZ()).toRotationMatrix();
    };
    auto acc = [&](double t) -> Vec {
        const double a = still ? 0 : -.48 * std::sin(2*t);
        return rotation(t).transpose() * Vec(a,0,9.81);
    };
    double t = 0;
    for (int i=0; i<200; ++i) {
        const Mat r = rotation(t);
        const Vec p(1.2 + .15*t + (still ? 0 : .12*std::sin(2*t)), .1, .2);
        Vec visual = (p + r*arm) * ((reversed ? -1 : 1)/gain) - r*arm;
        if (bad && i==111) visual.x() = NAN;
        if (s.sample(t, visual, r, arm)) return s.fit();
        for (int j=0; j<13+i%2; ++j) {
            const double dt = (gap && i==110 && j==4) ? .025 : .005;
            s.integrate(dt,acc(t),w,acc(t+dt),w);
            t += dt;
        }
        assert(s.fit().factor == 0.);
    }
    assert(false);
    return {};
}
int main() {
    for (double gain : {.75, .92, 1., 1.2, 1.4}) {
        const auto fit = simulate(gain);
        if (gain != 1.) assert(fit.needsUpdate());
        assert(std::abs(fit.factor - gain) < 1.e-4 && fit.correlation > .999);
    }
    StartupScale::Fit nearUnity{.985, .97, .1, .03};
    assert(!nearUnity.needsUpdate());
    nearUnity.factor = 1.1;
    assert(nearUnity.needsUpdate());
    assert(!simulate(1.,true).factor); // constant velocity
    assert(!simulate(1.,false,true).factor);
    assert(!simulate(1.,false,false,true).factor);
    assert(!simulate(1.,false,false,false,true).factor);
    assert(!simulate(2.).factor);
}
