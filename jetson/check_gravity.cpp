// Exercise the compiled initialization solver directly. No ROS nodes or devices.
#include "initial/initial_alignment.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

void RefineGravity(map<double, ImageFrame>&, Vector3d&, VectorXd&);
bool LinearAlignment(map<double, ImageFrame>&, Vector3d&, VectorXd&);

int main() {
    using V = Eigen::Vector3d;
    G = V(0, 0, 9.81007);
    TIC = {V::Zero()};
    const V truth = V(.32, -.47, 1.).normalized() * G.norm();
    const V tangent = truth.unitOrthogonal();
    constexpr double scale = 0.37, dt = 1.0 / 15;
    map<double, ImageFrame> frames;
    V p = V::Zero(), v(.06, .1, -.02);
    for (int i = 0; i <= WINDOW_SIZE; ++i) {
        auto &f = frames[i * dt];
        f.R = Matrix3d::Identity();
        if (i) {
            const V a(1.8 * cos(i*.55), .7 * sin(i*.76), .25 * cos(i*.32));
            f.pre_integration.reset(new IntegrationBase(V::Zero(), V::Zero(), V::Zero(), V::Zero()));
            auto &edge = *f.pre_integration;
            edge.sum_dt = dt;
            edge.delta_v = (a + truth) * dt;
            edge.delta_p = .5 * edge.delta_v * dt;
            p += v*dt + .5*a*dt*dt;
            v += a*dt;
        }
        f.T = p / scale;
    }
    for (int mode : {0, 1}) {
        if (setenv("VINS_REBUILD_GRAVITY", mode ? "1" : "0", 1)) return 1;
        for (double offset : {0., .05, .2, .4}) {
            V g = truth + offset*tangent;
            VectorXd x;
            RefineGravity(frames, g, x);
            const double error = (g-truth).norm();
            const double scale_error = std::abs(x(x.size()-1) / 100.0 - scale);
            std::printf("%d,%.2f,%.12g,%.12g\n", mode, offset, error, scale_error);
            if (!g.allFinite() || !x.allFinite() || ((mode || offset == 0.) &&
                    (error > 1e-7 || scale_error > 1e-7))) return 2;
        }
        // Test the actual full linear path, including its initial gravity guess.
        V g = V::Zero();
        VectorXd x;
        if (!LinearAlignment(frames, g, x) || !g.allFinite() || !x.allFinite() ||
            (g-truth).norm() > 1e-7 || std::abs(x(x.size()-1)-scale) > 1e-7) return 3;
    }
}
