// Synthetic pinhole geometry. No bag, middleware, or real camera needed.
#include "../vins/src/estimator/estimator.h"
#include <camodocal/camera_models/PinholeCamera.h>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace {
void require(bool ok, const char *what) {
    if (!ok) throw std::runtime_error(what);
}

// Half the points have known depth and are used to register the camera.
// All new points lie on a textured board at 2 m. They are NOT PnP inputs.
void scene(Estimator &e, double x, int anchors = 24) {
    e.f_manager.feature.clear();
    for (auto &p : e.Ps) p = Eigen::Vector3d(x, 0, 0);
    for (int i = 0; i < 48; ++i) {
        const bool known = i < anchors;
        const double depth = known ? 1.4 + (i % 5) * .25 : 2.;
        const double u = 100 + (i % 8) * 60 - 400 * x / depth;
        const double v = 85 + (i / 8) * 60;
        Eigen::Matrix<double,7,1> obs;
        obs << (u-320)/400, (v-240)/400, 1, u, v, 0, 0;
        e.f_manager.feature.emplace_back(i, WINDOW_SIZE-3);
        auto &f = e.f_manager.feature.back();
        f.feature_per_frame.assign(4, FeaturePerFrame(obs, 0.));
        f.solve_flag = known ? 1 : 0;
        f.estimated_depth = known ? depth : 5.;
    }
}

DepthHistory archive(Estimator &e, const cv::Mat &gray, int n) {
    DepthHistory h;
    for (int i = 0; i < n; ++i) {
        const int pixels = 8 + 4*i;
        scene(e, pixels/200.);
        cv::Mat old;
        cv::warpAffine(gray, old, cv::Matx23d(1,0,-pixels, 0,1,0), gray.size());
        h.record(e, old, 1. + .2*i, {});
    }
    scene(e, 0.);
    return h;
}
}

int main() {
    Estimator e;
    e.tic[0].setZero(); e.ric[0].setIdentity(); e.Headers[WINDOW_SIZE]=4.05;
    e.featureTracker.m_camera.emplace_back(new camodocal::PinholeCamera(
        "test",640,480,0,0,0,0,400,400,320,240));
    cv::Mat texture(480,640,CV_8UC1);
    cv::RNG(731).fill(texture,cv::RNG::UNIFORM,0,256);
    cv::GaussianBlur(texture,texture,{3,3},.7);
    auto single = archive(e,texture,1);
    single.recover(e,texture,4.); single.recover(e,texture,4.05);
    require(single.estimates.empty(),"one reference must not certify a point");
    auto h = archive(e,texture,6);
    auto stale = h;
    stale.recover(e,texture,124.); stale.recover(e,texture,124.05);
    require(stale.estimates.empty(),"expired reference accepted");
    auto sparse = h;
    scene(e,0.,11);
    sparse.recover(e,texture,4.); sparse.recover(e,texture,4.05);
    require(sparse.estimates.empty(),"insufficient anchors accepted");
    scene(e,0.);
    auto blank = h;
    cv::Mat flat(texture.size(),CV_8UC1,cv::Scalar(128));
    blank.recover(e,flat,4.); blank.recover(e,flat,4.05);
    require(blank.estimates.empty(),"textureless patch accepted");
    h.recover(e,texture,4.);
    require(h.estimates.empty(),"one current frame must not certify a point");
    h.recover(e,texture,4.05);
    require(h.estimates.size() >= 16,"too few synthetic points recovered");
    ceres::Problem problem;
    double values[48]{};
    require(!h.constrain(problem,0,values),"anchor changed");
    int accepted = 0;
    for (auto &f : e.f_manager.feature) {
        const int i = f.feature_id;
        if (!h.constrain(problem,i,values+i)) continue;
        require(i>=24 && std::abs(values[i]-.5)<.01,"incorrect inverse depth");
        f.solve_flag = 1;
        f.estimated_depth = accepted++ ? 2. : 3.;
    }
    h.validate(e);
    int rejected = 0;
    for (const auto &f : e.f_manager.feature) rejected += f.solve_flag==2;
    require(accepted>=16 && rejected==1,"post-solve mismatch not rejected");
}
