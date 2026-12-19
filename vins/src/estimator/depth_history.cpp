#include "estimator.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Pixel = cv::Point2f;
Vec centre(const Estimator &e, int i) { return e.Ps[i] + e.Rs[i] * e.tic[0]; }
Mat rotation(const Estimator &e, int i) { return e.Rs[i] * e.ric[0]; }
Pixel pixel(const FeaturePerId &f) {
    const auto &p = f.feature_per_frame.back().uv;
    return Pixel(p.x(), p.y());
}
bool current(const FeaturePerId &f) {
    return f.feature_per_frame.size() >= 4 &&
           f.start_frame + int(f.feature_per_frame.size()) == WINDOW_SIZE + 1;
}
bool inside(const cv::Mat &g, Pixel p) {
    return p.x >= 11 && p.y >= 11 && p.x < g.cols-11 && p.y < g.rows-11;
}
bool samePatch(const cv::Mat &a, Pixel x, const cv::Mat &b, Pixel y) {
    cv::Mat p, q, score;
    cv::getRectSubPix(a, {13,13}, x, p);
    cv::getRectSubPix(b, {13,13}, y, q);
    cv::Scalar mu, sd;
    cv::meanStdDev(p, mu, sd);
    if (sd[0] < 8) return false;
    cv::meanStdDev(q, mu, sd);
    if (sd[0] < 8) return false;
    cv::matchTemplate(p, q, score, cv::TM_CCOEFF_NORMED);
    return score.at<float>(0,0) >= .85f;
}
// One transient inverse-depth observation, never inserted into the prior.
class HistoryCost final : public ceres::SizedCostFunction<1,1> {
    double target_, weight_;
public:
    HistoryCost(double target, double weight) : target_(target), weight_(weight) {}
    bool Evaluate(const double *const *x, double *r, double **j) const override {
        r[0] = weight_ * (x[0][0] - target_);
        if (j && j[0]) *j[0] = weight_;
        return std::isfinite(r[0]);
    }
};
}

void DepthHistory::record(const Estimator &e, const cv::Mat &gray, double t,
                          const std::set<int> &removed) {
    if (gray.type() != CV_8UC1 || gray.empty() || !std::isfinite(t)) return;
    const Vec p = centre(e, WINDOW_SIZE);
    if (!p.allFinite()) return;
    while (!frames.empty() && t - frames.front().stamp > 120.) frames.pop_front();
    for (const auto &frame : frames)
        if ((p-frame.centre).norm() < .007) return;
    Frame next{t,p,gray,{}};
    for (const auto &f : e.f_manager.feature) {
        if (!current(f) || removed.count(f.feature_id) || !inside(gray,pixel(f))) continue;
        next.pixels.emplace(f.feature_id,pixel(f));
    }
    if (next.pixels.size() < 20) return;
    if (frames.size() >= 48) frames.pop_front();
    frames.push_back(std::move(next));
}

void DepthHistory::recover(const Estimator &e, const cv::Mat &gray, double t) {
    // Re-triangulate a NEW track against earlier images. Never assume an
    // old depth belongs to a nearby corner. Re-register each historical
    // frame from shared, still-solved landmarks in today's camera frame.
    const Vec c = centre(e,WINDOW_SIZE);
    const Mat r = rotation(e,WINDOW_SIZE);
    if (gray.type()!=CV_8UC1 || !c.allFinite() || !r.allFinite() || !std::isfinite(t) ||
        e.featureTracker.m_camera.empty()) return;
    const auto &cam = e.featureTracker.m_camera[0];
    if (!cam || cam->modelType()!=camodocal::Camera::PINHOLE) return;
    std::vector<double> pars;
    cam->writeParameters(pars);
    if (pars.size()!=8 || !(pars[4]>0 && pars[5]>0)) return;
    const cv::Matx33d K(pars[4],0,pars[6],0,pars[5],pars[7],0,0,1);
    const cv::Vec4d D(pars[0],pars[1],pars[2],pars[3]);
    std::vector<const FeaturePerId *> pending;
    std::vector<Pixel> uv;
    std::map<int,Vec> anchors;
    std::set<int> live;
    int solved=0;
    for (const auto &f:e.f_manager.feature) {
        if (!current(f)) continue;
        live.insert(f.feature_id);
        if (f.solve_flag==0 && inside(gray,pixel(f))) {
            pending.push_back(&f);
            uv.push_back(pixel(f));
        }
        if (f.solve_flag!=1 || !(f.estimated_depth>.1) || !std::isfinite(f.estimated_depth)) continue;
        ++solved;
        if (recovered.count(f.feature_id)) continue;
        const int j=f.start_frame;
        const Vec x = r.transpose()*(centre(e,j)-c+rotation(e,j)*
                                  (f.feature_per_frame.front().point*f.estimated_depth));
        if (x.allFinite() && x.z()>.1 && x.z()<20.) anchors.emplace(f.feature_id,x);
    }
    for (auto i=recovered.begin(); i!=recovered.end(); ) {
        if (!live.count(*i)) i=recovered.erase(i); else ++i;
    }
    for (auto i=evidence.begin(); i!=evidence.end(); ) {
        auto &v=i->second;
        v.erase(std::remove_if(v.begin(),v.end(),[t](const Observation &o){
            return !(t>=o.time && t-o.time<.8);
        }),v.end());
        if (v.empty() || !live.count(i->first)) i=evidence.erase(i); else ++i;
    }
    if (pending.empty() || anchors.size()<12 || 2*solved>int(live.size())) return;
    int attempts=0;
    for (size_t n=0; n<frames.size() && attempts<3; ++n) {
        const Frame &frame=frames[cursor++ % frames.size()];
        const double age=t-frame.stamp;
        if (age<.4 || age>120 || frame.gray.size()!=gray.size() ||
            (frame.centre-c).norm()<.012) continue;
        std::vector<cv::Point3d> xyz;
        std::vector<Pixel> points;
        for (const auto &entry:anchors) {
            const auto it=frame.pixels.find(entry.first);
            if (it==frame.pixels.end()) continue;
            const Vec &x=entry.second;
            xyz.emplace_back(x.x(),x.y(),x.z());
            points.push_back(it->second);
        }
        if (xyz.size()<12) continue;
        ++attempts;
        cv::Mat rv,tv,indices;
        if (!cv::solvePnPRansac(xyz,points,K,D,rv,tv,false,100,2.5,.99,indices,cv::SOLVEPNP_EPNP)
            || indices.rows<10 || 2*indices.rows<int(xyz.size())) continue;
        std::vector<cv::Point3d> good;
        std::vector<Pixel> measured;
        for (int i=0;i<indices.rows;++i) {
            const int j=indices.at<int>(i);
            good.push_back(xyz[j]); measured.push_back(points[j]);
        }
        cv::solvePnPRefineLM(good,measured,K,D,rv,tv);
        if (!cv::checkRange(rv) || !cv::checkRange(tv) || cv::norm(tv)<.01 || cv::norm(tv)>.25) continue;
        cv::Mat R;
        cv::Rodrigues(rv,R);
        Mat A; Vec B;
        cv::cv2eigen(R,A);cv::cv2eigen(tv,B);
        std::vector<cv::Point3d> initial;
        for (auto f:pending) {
            const Vec x=A*(2.*f->feature_per_frame.back().point)+B;
            initial.emplace_back(x.x(),x.y(),x.z());
        }
        std::vector<cv::Point2d> guess;
        cv::projectPoints(initial,cv::Vec3d(),cv::Vec3d(),K,D,guess);
        std::vector<Pixel> q(guess.begin(),guess.end()), back=uv, norm;
        if (!cv::checkRange(cv::Mat(q))) continue;
        std::vector<uchar> ok,reverse;
        std::vector<float> error;
        constexpr int flags=cv::OPTFLOW_USE_INITIAL_FLOW;
        const cv::TermCriteria stop(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.01);
        cv::calcOpticalFlowPyrLK(gray,frame.gray,uv,q,ok,error,{21,21},3,stop,flags);
        cv::calcOpticalFlowPyrLK(frame.gray,gray,q,back,reverse,error,{21,21},1,stop,flags);
        cv::undistortPoints(q,norm,K,D);
        for (size_t i=0;i<q.size();++i) {
            if (!ok[i] || !reverse[i] || cv::norm(uv[i]-back[i])>.6 || !inside(gray,q[i])) continue;
            const auto &f=*pending[i];
            const Vec ray=f.feature_per_frame.back().point;
            const Vec a=A*ray;
            const Eigen::Vector2d y(norm[i].x,norm[i].y);
            const Eigen::Vector2d u=a.head<2>()-a.z()*y, v=B.head<2>()-B.z()*y;
            if (!(v.norm()>.002 && u.norm()*FOCAL_LENGTH>3.)) continue;
            const double inv=-u.dot(v)/v.squaredNorm();
            const Vec p=a+inv*B;
            if (!(inv>.05 && inv<10. && p.z()>.1 &&
                  (p.hnormalized()-y).norm()*FOCAL_LENGTH<1.2)) continue;
            if (!samePatch(gray,uv[i],frame.gray,q[i])) continue;
            auto &list=evidence[f.feature_id];
            for (auto it=list.begin();it!=list.end();)
                if (it->reference==frame.stamp) it=list.erase(it); else ++it;
            list.push_back({t,frame.stamp,c+r*(ray/inv),v.norm()*FOCAL_LENGTH/p.z()});
        }
    }
    for (const auto *f:pending) {
        auto it=evidence.find(f->feature_id);
        if (it==evidence.end()) continue;
        const int j=f->start_frame;
        const Mat Q=rotation(e,j).transpose();
        const Vec P=centre(e,j);
        std::vector<double> ids;
        double strength=0,first=t,last=-1,lo=t,hi=-1;
        for (const auto &o:it->second) {
            const Vec x=Q*(o.world-P);
            if (!(x.z()>.1 && x.z()<20. &&
                  (x.hnormalized()-f->feature_per_frame.front().point.head<2>()).norm()*FOCAL_LENGTH<2.)) continue;
            ids.push_back(1./x.z());
            first=std::min(first,o.time);last=std::max(last,o.time);
            lo=std::min(lo,o.reference);hi=std::max(hi,o.reference);
            strength+=o.inverseSigma*o.inverseSigma;
        }
        if (ids.size()<2 || hi-lo<.10 || first==last || t-last>.15) continue;
        std::sort(ids.begin(),ids.end());
        if (ids.back()>ids.front()*1.2) continue;
        const double median=.5*(ids[(ids.size()-1)/2]+ids[ids.size()/2]);
        estimates.emplace(f->feature_id,Estimate{median,std::sqrt(strength)});
    }
}

bool DepthHistory::constrain(ceres::Problem &p,int id,double *x) {
    auto i=estimates.find(id);
    if (i==estimates.end()) return false;
    auto &z=i->second;
    *x=z.inverse;
    p.AddResidualBlock(new HistoryCost(z.inverse,z.weight),nullptr,x);
    z.used=true;
    return true;
}

void DepthHistory::validate(Estimator &e) {
    int accepted=0;
    for (auto &f:e.f_manager.feature) {
        auto it=estimates.find(f.feature_id);
        if (it==estimates.end() || !it->second.used) continue;
        if (f.solve_flag!=1 || !(f.estimated_depth>.1 &&
            std::abs(f.estimated_depth*it->second.inverse-1.)<.15)) {
            f.solve_flag=2;
            continue;
        }
        ++accepted;
        recovered.insert(f.feature_id);
        evidence.erase(f.feature_id);
    }
    std::fprintf(stderr,"VINS_HISTORY stamp=%.9f proposed=%zu accepted=%d\n",
                 e.Headers[WINDOW_SIZE],estimates.size(),accepted);
}
