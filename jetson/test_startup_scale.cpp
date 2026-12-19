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
    for (int i=0; i<320; ++i) {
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
// Feed a finite burst of acceleration to both sensors; integrate the
// visual position independently of the fit. No absolute endpoint is used.
void motionWindow(double from, double until, double gain, double expectedStart,
                  bool shouldWait, int gapFrame = -1, bool moveOrigin = false) {
    StartupScale s;
    Vec p = Vec::Zero(), v = Vec::Zero();
    bool waited = false;
    Vec prev = p;
    auto acc = [&](double t) -> Vec {
        return Vec(t >= from && t < until ? std::sin(6.*(t-from)) : 0., 0., 9.81);
    };
    for (int frame=0; frame<=420; ++frame) {
        const double t = frame*.05;
        const Mat basis = Eigen::AngleAxisd(moveOrigin ? .07*frame : 0.,Vec::UnitZ()).toRotationMatrix();
        const Vec origin(moveOrigin ? std::sin(12*t) : 0.,0.,0.);
        const Vec prevP=basis*(prev/gain)+origin;
        prev=p;
        if (s.sample(t,basis*(p/gain)+origin,basis,Vec::Zero(),
                     moveOrigin ? &prevP : nullptr, moveOrigin ? &basis : nullptr)) {
            assert(waited == shouldWait);
            if (expectedStart < 0) {
                assert(!s.fit().factor);
                if (gapFrame >= 0 || gain < 0) assert(t <= 11.05);
                else assert(t == 20.);
            } else {
                assert(t >= 11. && t < 20.);
                assert(std::abs(s.fit().factor-gain) < 1.e-5);
                assert(std::abs(s.windowStart()-expectedStart) < .01);
                s.checked = true;
                assert(!s.sample(t+.05,p,Mat::Identity(),Vec::Zero()));
            }
            return;
        }
        waited |= s.waiting();
        for (int j=0; j<10; ++j) {
            const double z = t+.005*j;
            const Vec a=acc(z), b=acc(z+.005);
            s.integrate(frame==gapFrame && j==0 ? .025 : .005,a,Vec::Zero(),b,Vec::Zero());
            const Vec dv=.005*(.5*(a+b)-Vec(0.,0.,9.81));
            p += .005*(v+.5*dv); v += dv;
        }
    }
    assert(false);
}
void revisedEdges() {
    StartupScaleWindow w;
    const Vec z = Vec::Zero(), arm(.01,0,0);
    const Mat id = Mat::Identity();
    for (int i=0; i<3; ++i) {
        if (i) w.integrate(.01,z,z,z,z);
        w.sample(.01*i,z,id,arm);
    }
    std::vector<StartupScaleWindow::Edge> edges(2,{z,id});
    const Mat r = Eigen::AngleAxisd(1.,Vec::UnitZ()).toRotationMatrix();
    const Mat rot[]{r,id};
    const Vec p[]{Vec(3,4,5),Vec(3,4,5)+r*Vec(.2,0,0)};
    const double skipped[]{0.,.02}, adjacent[]{.01,.02};
    w.revise(edges,skipped,p,rot,2,arm);
    assert(edges[0].step.isZero() && edges[1].step.isZero());
    w.revise(edges,adjacent,p,rot,2,arm);
    assert(edges[0].step.isZero());
    assert(edges[1].step.isApprox(Vec(.2,0,0)+r.transpose()*arm-arm));
    assert(edges[1].turn.isApprox(r.transpose()));
    w.compose(edges,id);
    assert(w.valid());
    edges.pop_back();
    w.compose(edges,id);
    assert(!w.valid());
}
int main() {
    revisedEdges();
    motionWindow(0.,4.,1.1,0.,false,-1,true);  // changes of local origin and yaw
    motionWindow(0.,4.,-1.,-1.,false,-1,true); // conflict still rejected
    motionWindow(22.,23.,1.,-1.,true,-1,true); // changing origin alone is not motion
    motionWindow(0.,4.,1.1,0.,false);           // short startup burst
    motionWindow(0.,4.,-1.,-1.,false);         // early sensor disagreement
    motionWindow(0.,4.,1.,-1.,false,30);       // invalid early IMU step
    motionWindow(0.,15.,1.,6.,false);          // do not prefer a valid burst
    motionWindow(0.,5.95,.95,5.,false);        // preserve the second choice
    motionWindow(5.,15.,1.1,6.,false);          // primary has priority
    motionWindow(5.,5.95,.95,5.,false);        // previously missed burst
    motionWindow(5.,5.95,.95,-1.,false,110);   // no recovery across an IMU gap
    motionWindow(5.,16.,-1.,-1.,false);        // conflict, not weak excitation
    motionWindow(22.,23.,1.,-1.,true);         // no motion: bounded wait
    motionWindow(11.,18.,1.1,6.5,true);        // new motion during wait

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
