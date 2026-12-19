#pragma once
#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <deque>
#include <map>
#include <set>
#include <vector>

class Estimator;
namespace ceres { class Problem; }

// Experimental monocular bench mode. Only the estimator thread owns this
// archive. It never reconnects track IDs or writes a published pose.
class DepthHistory {
    struct Frame {
        double stamp;
        Eigen::Vector3d centre;
        cv::Mat gray;
        std::map<int, cv::Point2f> pixels;
    };
    struct Observation {
        double time, reference;
        Eigen::Vector3d world;
        double inverseSigma;
    };
    struct Estimate {
        double inverse, weight;
        bool used = false;
    };
    std::deque<Frame> frames;
    std::map<int, std::vector<Observation>> evidence;
    std::set<int> recovered;
    size_t cursor = 0;
public:
    std::map<int, Estimate> estimates;
    void record(const Estimator &, const cv::Mat &, double, const std::set<int> &);
    void recover(const Estimator &, const cv::Mat &, double);
    bool constrain(ceres::Problem &, int, double *);
    void validate(Estimator &);
};
