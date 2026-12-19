/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "estimator.h"
#include "../initial/initial_parallax.h"
#include "../initial/initial_depth.h"
#include "../utility/visualization.h"
#include <cmath>
#include <iterator>
#include <cstdio>
#include <ctime>
#include <cstdlib>
#include <cstring>

namespace {
// Bench experiment: hold only inverse depths, never poses, on weak tracks.
// Re-evaluate from scratch for every new problem. This threshold is in
// nominal focal-length pixels, not a cutoff on estimated range or position.
bool lowParallaxExperiment()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_HOLD_WEAK_DEPTH");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled && USE_IMU && !STEREO && !ESTIMATE_TD && !ESTIMATE_EXTRINSIC;
}

// DCW2 bench only: the working scene is beyond 10 cm. A tiny positive
// depth is not a usable estimate. Reject it instead of pinning it to 10 cm.
constexpr double kMinSceneDepth = 0.1;
bool guardDepth()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_GUARD_DEPTH");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled && lowParallaxExperiment();
}

bool guardScale()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_GUARD_SCALE");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled;
}

// Isolate the new initialization and IMU sampling path from existing profiles.
bool metricGuard()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_METRIC_GUARD");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled && guardScale() && guardDepth();
}

bool refineScale()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_REFINE_SCALE");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled && metricGuard();
}

bool useDepthHistory()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_DEPTH_HISTORY");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled && refineScale();
}

// Separate opt-in: rejecting weak initialization pairs can change the
// estimated scale even after the five-second startup screen succeeds.
bool guardInitialParallax()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_GUARD_INIT_PARALLAX");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled && guardScale() && guardDepth();
}

bool motionStart()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VINS_MOTION_START");
        return v && std::strcmp(v, "1") == 0;
    }();
    return enabled && useDepthHistory() && guardInitialParallax() && MULTIPLE_THREAD && USE_IMU && !STEREO;
}

// Match StateTrace's lower median and DepthTrace's retained IDs, even with
// all diagnostic logging disabled. Do not use post-slide depths as inputs.
struct ScaleFrame {
    double depth = -1;
    std::set<int> candidates;
    void capture(const FeatureManager &fm, int current) {
        std::vector<double> depths;
        for (const auto &f : fm.feature) {
            const int n = static_cast<int>(f.feature_per_frame.size());
            if (n < 4 || f.start_frame + n - 1 != current ||
                !std::isfinite(f.estimated_depth) || f.estimated_depth <= 0) continue;
            depths.push_back(f.estimated_depth);
            candidates.insert(f.feature_id);
        }
        if (!depths.empty()) {
            auto mid = depths.begin() + (depths.size() - 1) / 2;
            std::nth_element(depths.begin(), mid, depths.end());
            depth = *mid;
        }
    }
    std::set<int> retained(const FeatureManager &fm, size_t &solved) const {
        std::set<int> ids;
        solved = 0;
        for (const auto &f : fm.feature) {
            if (!candidates.count(f.feature_id)) continue;
            ids.insert(f.feature_id);
            // optimization() restores flag 0 for constant, unsolved seeds.
            if (f.solve_flag == 1 && std::isfinite(f.estimated_depth) &&
                f.estimated_depth > kMinSceneDepth) ++solved;
        }
        return ids;
    }
};

bool usableDepth(double depth)
{
    return std::isfinite(depth) && depth > kMinSceneDepth;
}

// A temporary trust term on a carried landmark, not a range measurement.
// It is intentionally NOT added to the marginalization prior. Its centre is
// re-evaluated at each frame after the previous change of camera origin.
class DepthStepCost final : public ceres::SizedCostFunction<1, 1> {
public:
    DepthStepCost(double depth, bool refined) : depth_(depth),
        relative_step_((metricGuard() && !refined) ? 0.0025 : 0.005) {}
    bool Evaluate(double const *const *x, double *r, double **j) const override {
        // A soft per-solve trust term, never a hard limit or a pose scale.
        r[0] = (x[0][0] * depth_ - 1.0) / relative_step_;
        if (j && j[0]) j[0][0] = depth_ / relative_step_;
        return true;
    }
private:
    double depth_, relative_step_;
};

bool weakBearingChange(const FeaturePerId &id, const Matrix3d *rotations,
                       const Matrix3d &camera_to_body)
{
    const auto &views = id.feature_per_frame;
    if (views.size() < 2) return false;
    const Matrix3d first = rotations[id.start_frame] * camera_to_body;
    const Vector3d ray = first * views.front().point.normalized();
    // With a stationary camera a single noisy view is not triangulation
    // evidence. Require repeated parallax on tracks used by the solver.
    const bool guarded = guardDepth();
    const double pixel_threshold = guarded ? 2.0 : 1.0;
    int required = guarded && views.size() >= 4 ? 2 : 1;
    const double limit = pixel_threshold / FOCAL_LENGTH;
    for (size_t i = 1; i < views.size(); ++i) {
        const Vector3d other = rotations[id.start_frame + i] *
            (camera_to_body * views[i].point.normalized());
        if ((other - ray).squaredNorm() < limit * limit) continue;
        if (--required == 0) return false;
    }
    return true;
}

// All timestamps below belong to the same measurement thread. Wall time
// includes preemption and blocked I/O; CPU time excludes both.
struct PhaseClock {
    using Clock = std::chrono::steady_clock;
    Clock::time_point wall;
    double cpu_ms;

    static PhaseClock now() {
        timespec t{};
        const auto wall = Clock::now();
        const bool valid = clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t) == 0;
        return {wall, valid ? t.tv_sec * 1000.0 + t.tv_nsec / 1e6 : NAN};
    }

    double since(const PhaseClock &start) const {
        return std::chrono::duration<double, std::milli>(wall - start.wall).count();
    }
};

struct Measurements {
    PhaseClock previous_pub{}, previous_done{}, dequeued{}, imu_ready{}, image{}, printed{},
               solve{}, solved{}, logged{}, shifted{}, refreshed{}, prepared{};
    SolverTiming timing;
    bool valid = false;

    void before_publish(double stamp) {
        const auto current = PhaseClock::now();
        const double gap = current.since(previous_pub);
        if (valid && gap > 100.0) {
            // Emit only after the current pose has been published (see finish).
            std::snprintf(report, sizeof(report),
                "VINS_PHASE stamp=%.6f gap=%.3f tail=%.3f feature=%.3f imu=%.3f "
                "ingest=%.3f cout=%.3f prepare=%.3f solve=%.3f log=%.3f "
                "slide=%.3f refresh=%.3f output=%.3f pose=%.3f cpu=%.3f\n",
                stamp, gap, previous_done.since(previous_pub), dequeued.since(previous_done),
                imu_ready.since(dequeued), image.since(imu_ready), printed.since(image),
                solve.since(printed), solved.since(solve), logged.since(solved),
                shifted.since(logged), refreshed.since(shifted), prepared.since(refreshed),
                current.since(prepared), current.cpu_ms - previous_pub.cpu_ms);
        }
        previous_pub = current;
        valid = true;
    }

    void finish() {
        if (report[0]) {
            std::fputs(report, stderr);
            report[0] = 0;
        }
        previous_done = PhaseClock::now();
    }
    char report[512]{};
};
thread_local Measurements phases;

// Opt-in bench diagnostics only. Snapshot the same nonlinear frame before
// sliding; emit after publishing and unlocking, without retaining solver data.
struct StateTrace {
    const bool enabled = [] {
        const char *value = std::getenv("VINS_STATE_LOG");
        return value && std::strcmp(value, "1") == 0;
    }();
    Vector3d previous, predicted;
    double initial_cost, final_cost, max_imu_s;
    int termination, iterations, skipped, prior;
    char line[1280]{};

    void capture(double stamp, bool key, double span, const FeatureManager &fm,
                 size_t rejected, const Vector3d &position, const Vector3d &velocity,
                 const Vector3d &ba, const Vector3d &bg, int current) {
        int used = 0, active = 0, invalid = 0;
        std::vector<double> depths;
        depths.reserve(fm.feature.size());
        for (const auto &f : fm.feature) {
            const int n = static_cast<int>(f.feature_per_frame.size());
            if (n < 4) continue;
            ++used;
            if (f.start_frame + n - 1 != current) continue;
            ++active;
            if (!std::isfinite(f.estimated_depth) || f.estimated_depth <= 0) ++invalid;
            else depths.push_back(f.estimated_depth);
        }
        std::sort(depths.begin(), depths.end());
        const auto quantile = [&](size_t percent) {
            return depths.empty() ? -1.0 : depths[(depths.size() - 1) * percent / 100];
        };
        const int length = std::snprintf(line, sizeof(line),
            "VINS_STATE stamp=%.9f key=%d span_s=%.9g max_imu_s=%.9g skipped=%d prior=%d "
            "tracked=%d new=%d long=%d used=%d active=%d invalid=%d rejected=%zu "
            "parallax_px=%.9g d10_m=%.9g d50_m=%.9g d90_m=%.9g "
            "cost0=%.10g cost1=%.10g term=%d iterations=%d "
            "pred_mm=%.9g correction_mm=%.9g step_mm=%.9g speed=%.9g "
            "bax=%.9g bay=%.9g baz=%.9g bgx=%.9g bgy=%.9g bgz=%.9g\n",
            stamp, int(key), span, max_imu_s, skipped, prior,
            fm.last_track_num, fm.new_feature_num, fm.long_track_num, used, active,
            invalid, rejected, fm.last_average_parallax, quantile(10), quantile(50),
            quantile(90), initial_cost, final_cost, termination, iterations,
            (predicted - previous).norm() * 1000, (position - predicted).norm() * 1000,
            (position - previous).norm() * 1000, velocity.norm(),
            ba.x(), ba.y(), ba.z(), bg.x(), bg.y(), bg.z());
        if (length < 0 || static_cast<size_t>(length) >= sizeof(line))
            std::strcpy(line, "VINS_STATE_ERROR formatting\n");
    }
    void emit() {
        if (!line[0]) return;
        std::fputs(line, stderr);
        line[0] = 0;
    }
};
thread_local StateTrace state_trace;

// Experimental logging only. Keep one frame of tracks by ID; a median alone
// cannot distinguish replacing features from changing the same features.
struct DepthTrace {
    const bool enabled = [] {
        const char *v = std::getenv("VINS_DEPTH_LOG");
        return v && std::strcmp(v, "1") == 0;
    }();
    struct Track {
        int length, anchor;
        double before, triangulated = -1, solved = -1, shifted = -1;
        bool rejected = false, retained = false;
    };
    std::map<int, Track> tracks;
    double stamp = 0;
    bool ready = false;

    void begin(double time, const FeatureManager &fm, int current) {
        tracks.clear();
        stamp = time;
        ready = false;
        for (const auto &f : fm.feature) {
            const int n = static_cast<int>(f.feature_per_frame.size());
            if (n >= 2 && f.start_frame + n - 1 == current)
                tracks.emplace(f.feature_id, Track{n, f.start_frame, f.estimated_depth});
        }
    }
    void snapshot(const FeatureManager &fm, double Track::*field,
                  const std::set<int> *outliers = nullptr) {
        for (const auto &f : fm.feature) {
            auto it = tracks.find(f.feature_id);
            if (it == tracks.end()) continue;
            Track &t = it->second;
            t.*field = f.estimated_depth;
            if (outliers) t.rejected = outliers->count(f.feature_id) != 0;
            if (field == &Track::shifted) t.retained = true;
        }
        if (field == &Track::shifted) ready = true;
    }
    void emit() {
        if (!ready) return;
        ready = false;
        char buf[256];
        std::string line;
        line.reserve(80 * tracks.size() + 100);
        std::snprintf(buf, sizeof(buf), "VINS_DEPTH stamp=%.9f count=%zu", stamp, tracks.size());
        line += buf;
        for (const auto &entry : tracks) {
            const Track &t = entry.second;
            const int size = std::snprintf(buf, sizeof(buf),
                " %d,%d,%d,%.9g,%.9g,%.9g,%d,%d,%.9g", entry.first, t.length, t.anchor,
                t.before, t.triangulated, t.solved, int(t.rejected), int(t.retained), t.shifted);
            if (size < 0 || static_cast<size_t>(size) >= sizeof(buf)) {
                std::fputs("VINS_DEPTH_ERROR formatting\n", stderr);
                return;
            }
            line += buf;
        }
        line += '\n';
        std::fputs(line.c_str(), stderr);
    }
};
thread_local DepthTrace depth_trace;


// Optional bench-only decomposition. Evaluate the existing objective with its
// loss functions, outside Solve(), before double2vector changes coordinates.
struct CostBreakdown {
    double prior = 0, imu = 0, visual = 0;
    int failures = 0;

    explicit CostBreakdown(const ceres::Problem &problem) {
        std::vector<ceres::ResidualBlockId> ids;
        problem.GetResidualBlocks(&ids);
        for (const auto id : ids) {
            const auto *factor = problem.GetCostFunctionForResidualBlock(id);
            double value = 0;
            if (!problem.EvaluateResidualBlock(id, true, &value, nullptr, nullptr) ||
                !std::isfinite(value)) {
                ++failures;
                continue;
            }
            if (dynamic_cast<const MarginalizationFactor *>(factor) ||
                dynamic_cast<const DepthStepCost *>(factor)) prior += value;
            else if (dynamic_cast<const IMUFactor *>(factor)) imu += value;
            else if (dynamic_cast<const ProjectionTwoFrameOneCamFactor *>(factor) ||
                     dynamic_cast<const ProjectionTwoFrameTwoCamFactor *>(factor) ||
                     dynamic_cast<const ProjectionOneFrameTwoCamFactor *>(factor)) visual += value;
            else ++failures; // Do not silently count unknown factors as visual.
        }
    }
};

struct CostTrace {
    const bool enabled = [] {
        const char *value = std::getenv("VINS_COST_LOG");
        return value && std::strcmp(value, "1") == 0;
    }();
    char line[640]{};
    void record(double stamp, const CostBreakdown &a, const CostBreakdown &b,
                const ceres::Solver::Summary &summary) {
        const int n = std::snprintf(line, sizeof(line),
            "VINS_COST stamp=%.9f prior0=%.12g imu0=%.12g visual0=%.12g total0=%.12g "
            "prior1=%.12g imu1=%.12g visual1=%.12g total1=%.12g failures=%d\n",
            stamp, a.prior, a.imu, a.visual, summary.initial_cost,
            b.prior, b.imu, b.visual, summary.final_cost, a.failures + b.failures);
        if (n < 0 || static_cast<size_t>(n) >= sizeof(line))
            std::strcpy(line, "VINS_COST_ERROR formatting\n");
    }
    void emit() {
        if (line[0]) std::fputs(line, stderr);
        line[0] = 0;
    }
};
thread_local CostTrace cost_trace;
} // namespace

void vinsBeforePublish(double stamp) { phases.before_publish(stamp); }

// clearState() also releases previous window data. The first call must be
// safe for a local Estimator, not only a zero-initialized global instance.
Estimator::Estimator() : pre_integrations{}, f_manager{Rs}, last_marginalization_info(nullptr)
{
    ROS_INFO("init begins");
    initThreadFlag = false;
    clearState();
}

Estimator::~Estimator()
{
    shutdown();
}

void Estimator::shutdown()
{
    stopRequested.store(true);
    if (processThread.joinable())
        processThread.join();
}

void Estimator::clearState()
{
    mProcess.lock();
    if (guardScale()) {
        std::lock_guard<std::mutex> lock(mPropagate);
        allowPropagation = false;
        scaleGuard = ScaleGuard{};
    }
    mBuf.lock();
    startupScale = StartupScale{};
    history = DepthHistory{};
    historyImages.clear();
    benchStart = BenchStart{};
    preRoll.clear();
    firstSample.reset();
    benchTurn = BenchTurn{};
    trackingStarted = invalidPreRoll = false;
    startAnnounced = false;
    while(!accBuf.empty())
        accBuf.pop();
    while(!gyrBuf.empty())
        gyrBuf.pop();
    while(!featureBuf.empty())
        featureBuf.pop();
    mBuf.unlock();

    prevTime = -1;
    curTime = 0;
    openExEstimation = 0;
    initP = Eigen::Vector3d(0, 0, 0);
    initR = Eigen::Matrix3d::Identity();
    inputImageCnt = 0;
    initFirstPoseFlag = false;

    for (int i = 0; i < WINDOW_SIZE + 1; i++)
    {
        Rs[i].setIdentity();
        Ps[i].setZero();
        Vs[i].setZero();
        Bas[i].setZero();
        Bgs[i].setZero();
        dt_buf[i].clear();
        linear_acceleration_buf[i].clear();
        angular_velocity_buf[i].clear();

        if (pre_integrations[i] != nullptr)
        {
            delete pre_integrations[i];
            pre_integrations[i] = nullptr;
        }
        pre_integrations[i] = nullptr;
    }

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        tic[i] = Vector3d::Zero();
        ric[i] = Matrix3d::Identity();
    }

    first_imu = false,
    sum_of_back = 0;
    sum_of_front = 0;
    frame_count = 0;
    solver_flag = INITIAL;
    initial_timestamp = 0;
    all_image_frame.clear();

    if (last_marginalization_info != nullptr)
    {
        delete last_marginalization_info;
        last_marginalization_info = nullptr;
    }

    tmp_pre_integration = nullptr;
    last_marginalization_info = nullptr;
    last_marginalization_parameter_blocks.clear();

    f_manager.clearState();

    failure_occur = 0;

    mProcess.unlock();
}

void Estimator::setParameter()
{
    mProcess.lock();
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        tic[i] = TIC[i];
        ric[i] = RIC[i];
        cout << " exitrinsic cam " << i << endl  << ric[i] << endl << tic[i].transpose() << endl;
    }
    f_manager.setRic(ric);
    ProjectionTwoFrameOneCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    ProjectionTwoFrameTwoCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    ProjectionOneFrameTwoCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    td = TD;
    g = G;
    cout << "set g " << g.transpose() << endl;
    featureTracker.readIntrinsicParameter(CAM_NAMES);

    std::cout << "MULTIPLE_THREAD is " << MULTIPLE_THREAD << '\n';
    if (MULTIPLE_THREAD && !initThreadFlag)
    {
        initThreadFlag = true;
        processThread = std::thread(&Estimator::processMeasurements, this);
    }
    mProcess.unlock();
}

void Estimator::changeSensorType(int use_imu, int use_stereo)
{
    bool restart = false;
    mProcess.lock();
    if(!use_imu && !use_stereo)
        printf("at least use two sensors! \n");
    else
    {
        if(USE_IMU != use_imu)
        {
            USE_IMU = use_imu;
            if(USE_IMU)
            {
                // reuse imu; restart system
                restart = true;
            }
            else
            {
                if (last_marginalization_info != nullptr)
                    delete last_marginalization_info;

                tmp_pre_integration = nullptr;
                last_marginalization_info = nullptr;
                last_marginalization_parameter_blocks.clear();
            }
        }
        
        STEREO = use_stereo;
        printf("use imu %d use stereo %d\n", USE_IMU, STEREO);
    }
    mProcess.unlock();
    if(restart)
    {
        clearState();
        setParameter();
    }
}

void Estimator::inputImage(double t, const cv::Mat &_img, const cv::Mat &_img1)
{
    if (motionStart()) {
        std::unique_lock<std::mutex> lock(mBuf);
        if (invalidPreRoll) return;
        if (!trackingStarted) {
            if (!std::isfinite(t) || (!preRoll.empty() &&
                (t <= preRoll.back().first || t - preRoll.back().first > .2))) {
                invalidPreRoll = true;
                std::fprintf(stderr,"VINS_PREROLL state=INVALID reason=image_time\n");
                return;
            }
            preRoll.emplace_back(t, _img.clone());
            if (!firstSample && preRoll.size() == 2) {
                firstSample = t + td;
                std::fprintf(stderr,"VINS_STARTUP state=KEEP_STILL stamp=%.9f\n",t);
            }
            while (preRoll.size() > 64 || t-preRoll.front().first > 1.5) preRoll.pop_front();
            const auto edge = benchTurn.edge();
            if (!edge || t+td < *edge) return;
            const double start = *edge - 1.;
            if (preRoll.front().first+td > start || accBuf.empty() || accBuf.front().first > start) {
                invalidPreRoll = true;
                std::fprintf(stderr,"VINS_PREROLL state=INVALID reason=missing_history\n");
                return;
            }
            while (preRoll.front().first+td < start) preRoll.pop_front();
            // Discard only the unused prefix. Retain the previous IMU sample.
            while (accBuf.size() > 1 && accBuf.front().first < start-.02) {
                accBuf.pop(); gyrBuf.pop();
            }
            auto frames = std::move(preRoll);
            trackingStarted = true;
            lock.unlock();
            std::fprintf(stderr,"VINS_PREROLL state=START trigger=%.9f first=%.9f count=%zu\n",
                         *edge,frames.front().first,frames.size());
            for (const auto &frame : frames) trackInput(frame.first,frame.second,cv::Mat());
            return;
        }
    }
    trackInput(t,_img,_img1);
}

void Estimator::trackInput(double t, const cv::Mat &_img, const cv::Mat &_img1)
{
    inputImageCnt++;
    map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> featureFrame;
    TicToc featureTrackerTime;

    if(_img1.empty())
        featureFrame = featureTracker.trackImage(t, _img);
    else
        featureFrame = featureTracker.trackImage(t, _img, _img1);
    //printf("featureTracker time: %f\n", featureTrackerTime.toc());

    if (SHOW_TRACK)
    {
        cv::Mat imgTrack = featureTracker.getTrackImage();
        pubTrackImage(imgTrack, t);
    }
    
    if(MULTIPLE_THREAD)  
    {     
        if(inputImageCnt % 2 == 0)
        {
            mBuf.lock();
            featureBuf.push(make_pair(t, featureFrame));
            if (useDepthHistory()) {
                historyImages[t] = _img.clone();
                while (historyImages.size() > 8) historyImages.erase(historyImages.begin());
            }
            mBuf.unlock();
        }
    }
    else
    {
        mBuf.lock();
        featureBuf.push(make_pair(t, featureFrame));
        mBuf.unlock();
        TicToc processTime;
        processMeasurements();
        printf("process time: %f\n", processTime.toc());
    }
    
}

void Estimator::inputIMU(double t, const Vector3d &linearAcceleration, const Vector3d &angularVelocity)
{
    mBuf.lock();
    if (motionStart() && !trackingStarted && firstSample && !invalidPreRoll &&
        (!std::isfinite(t) || !linearAcceleration.allFinite() || !angularVelocity.allFinite() ||
         (!accBuf.empty() && (t <= accBuf.back().first || t-accBuf.back().first > .020)))) {
        invalidPreRoll = true;
        std::fprintf(stderr,"VINS_PREROLL state=INVALID reason=imu_input\n");
    }
    accBuf.push(make_pair(t, linearAcceleration));
    gyrBuf.push(make_pair(t, angularVelocity));
    if (motionStart() && !trackingStarted) {
        while (accBuf.size()>1024 || t-accBuf.front().first>2.) {
            accBuf.pop(); gyrBuf.pop();
        }
        if (firstSample && t > *firstSample && !invalidPreRoll) {
            if (!benchStart.quiet()) {
                const auto &a=linearAcceleration; const auto &w=angularVelocity;
                benchStart.observe(t,{a.x(),a.y(),a.z()},{w.x(),w.y(),w.z()},G.norm());
                if (benchStart.quiet()) {
                    std::fprintf(stderr,"VINS_STARTUP state=MOVE stamp=%.9f\n",t);
                    startAnnounced = true;
                }
            } else benchTurn.observe(t,angularVelocity.norm());
        }
    }
    //printf("input imu with time %f \n", t);
    mBuf.unlock();

    if (solver_flag == NON_LINEAR)
    {
        mPropagate.lock();
        fastPredictIMU(t, linearAcceleration, angularVelocity);
        if (!guardScale() || (allowPropagation && t >= propagationBase && t - propagationBase <= 0.2))
            pubLatestOdometry(latest_P, latest_Q, latest_V, t);
        mPropagate.unlock();
    }
}

void Estimator::inputFeature(double t, const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &featureFrame)
{
    ROS_ERROR("deprecated at VINS-Fusion");
    assert(0);
    mBuf.lock();
    featureBuf.push(make_pair(t, featureFrame));
    mBuf.unlock();

    if(!MULTIPLE_THREAD)
        processMeasurements();
}


bool Estimator::getIMUInterval(double t0, double t1, vector<pair<double, Eigen::Vector3d>> &accVector, 
                                vector<pair<double, Eigen::Vector3d>> &gyrVector)
{
    if(accBuf.empty())
    {
        printf("not receive imu\n");
        return false;
    }
    // printf("get imu from %f %f\n", t0, t1);
    // printf("imu fornt time %f   imu end time %f\n", accBuf.front().first, accBuf.back().first);
    if (metricGuard() && !(t1 > t0)) return false;
    if(t1 <= accBuf.back().first)
    {
        while (accBuf.front().first <= t0)
        {
            // std::cout << "t_imu: " << std::fixed << accBuf.front().first << "  t_0: " << std::fixed << t0 << "   gyr_buf size: " << gyrBuf.size() << std::endl;
            // std::cout << "1) acc pop" << std::endl;
            accBuf.pop();
            // std::cout << "1) gyr pop" << std::endl;
            gyrBuf.pop();
        }
        // Only count raw samples after the first image. Neither pre-roll
        // from before the camera started nor interpolated samples qualify.
        const bool observe_start = metricGuard() && first_imu && !benchStart.quiet();
        while (accBuf.front().first < t1)
        {
            if (observe_start) {
                const auto &a = accBuf.front().second;
                const auto &w = gyrBuf.front().second;
                benchStart.observe(accBuf.front().first, {a.x(), a.y(), a.z()},
                                   {w.x(), w.y(), w.z()}, G.norm());
            }
            accVector.push_back(accBuf.front());
            // std::cout << "2) acc pop" << std::endl;
            accBuf.pop();
            gyrVector.push_back(gyrBuf.front());
            // std::cout << "2) gyr pop" << std::endl;
            gyrBuf.pop();
        }
        // Keep the right-hand sample in the queues for the next interval.
        // Integrate only to the image boundary, not with a future reading.
        if (metricGuard() && accBuf.front().first > t1 && (!accVector.empty() || first_imu)) {
            const double left = accVector.empty() ? t0 : accVector.back().first;
            const auto &acc = accVector.empty() ? acc_0 : accVector.back().second;
            const auto &gyr = gyrVector.empty() ? gyr_0 : gyrVector.back().second;
            const double w = (t1 - left) / (accBuf.front().first - left);
            accVector.emplace_back(t1, (acc + w * (accBuf.front().second - acc)).eval());
            gyrVector.emplace_back(t1, (gyr + w * (gyrBuf.front().second - gyr)).eval());
        } else {
            accVector.push_back(accBuf.front());
            gyrVector.push_back(gyrBuf.front());
        }
    }
    else
    {
        printf("wait for imu\n");
        return false;
    }
    return true;
}

bool Estimator::IMUAvailable(double t)
{
    std::lock_guard<std::mutex> lock(mBuf);
    if(!accBuf.empty() && t <= accBuf.back().first)
        return true;
    else
        return false;
}

void Estimator::processMeasurements()
{
    while (!stopping())
    {
        // cout << "[processMeasurements]  loop - start" << endl;

        pair<double, map<int, vector<pair<int, Eigen::Matrix<double, 7, 1> > > > > feature;
        vector<pair<double, Eigen::Vector3d>> accVector, gyrVector;
        std::unique_lock<std::mutex> queue_lock(mBuf);
        const bool ready = !featureBuf.empty();
        if (ready) feature = featureBuf.front();
        queue_lock.unlock();
        if (ready)
        {
            // cout << "1" << endl;
            phases.dequeued = PhaseClock::now();
            curTime = feature.first + td;
            // std::cout << "t0: " << std::fixed << curTime << std::endl;
            while(1)
            {
                // No further IMU callbacks are guaranteed once spin returns.
                if (stopping())
                    return;
                if ((!USE_IMU  || IMUAvailable(feature.first + td)))
                    break;
                else
                {
                    printf("wait for imu ... \n");
                    if (! MULTIPLE_THREAD)
                        return;
                    std::chrono::milliseconds dura(5);
                    std::this_thread::sleep_for(dura);
                }
            }
            // cout << "2" << endl;
            phases.imu_ready = PhaseClock::now();
            mBuf.lock();
            if (featureBuf.empty() || featureBuf.front().first != feature.first) {
                mBuf.unlock();
                continue;
            }
            if(USE_IMU)
            {
                // cout << "2-1)" << endl;
                // At startup a camera can precede the very first IMU sample.
                // There is no left endpoint yet; wait for a bracketed image.
                if (metricGuard() && !first_imu && !accBuf.empty() && accBuf.front().first > curTime) {
                    featureBuf.pop();
                    mBuf.unlock();
                    continue;
                }
                if (!getIMUInterval(prevTime, curTime, accVector, gyrVector)) {
                    featureBuf.pop();
                    mBuf.unlock();
                    if (guardScale()) {
                        std::lock_guard<std::mutex> process(mProcess);
                        std::lock_guard<std::mutex> propagate(mPropagate);
                        scaleGuard.hold("source_time");
                        allowPropagation = false;
                        std::fprintf(stderr, "VINS_SCALE stamp=%.9f state=HOLD reason=%s\n",
                                     feature.first, scaleGuard.reason());
                    }
                    continue;
                }
                // cout << "2-2)" << endl;
            }

            cv::Mat gray;
            auto frame = historyImages.find(feature.first);
            if (frame != historyImages.end()) {
                gray = frame->second;
                historyImages.erase(historyImages.begin(), std::next(frame));
            }
            featureBuf.pop();
            mBuf.unlock();

            // Reset must not clear the startup fit between IMU integration
            // and its matching image. Never acquire mProcess holding mBuf.
            mProcess.lock();
            if(USE_IMU)
            {
                if(!initFirstPoseFlag)
                    initFirstIMUPose(accVector);
                for(size_t i = 0; i < accVector.size(); i++)
                {
                    double dt;
                    if(i == 0)
                        dt = accVector[i].first - prevTime;
                    else if (i == accVector.size() - 1)
                        dt = curTime - accVector[i - 1].first;
                    else
                        dt = accVector[i].first - accVector[i - 1].first;
                    processIMU(accVector[i].first, dt, accVector[i].second, gyrVector[i].second);
                }
            }
            // cout << "4" << endl;

            const auto previousGuardState = scaleGuard.state();
            const bool initializing = solver_flag == INITIAL;
            if (guardScale() && !guardDepth()) scaleGuard.hold("unsupported_config");
            phases.timing = {};
            processImage(feature.second, feature.first, gray);
            if (guardScale() && (previousGuardState != scaleGuard.state() ||
                (initializing && solver_flag == NON_LINEAR && scaleGuard.state() == ScaleGuard::State::Wait)))
                std::fprintf(stderr, "VINS_SCALE stamp=%.9f state=%s reason=%s\n",
                             feature.first, scaleGuard.label(), scaleGuard.reason());
            prevTime = curTime;

            // cout << "5" << endl;

            printStatistics(*this, 0);

            std_msgs::msg::Header header;
            header.frame_id = "world";

            int sec_ts = (int)feature.first;
            uint nsec_ts = (uint)((feature.first - sec_ts) * 1e9);
            header.stamp.sec = sec_ts;
            header.stamp.nanosec = nsec_ts;

            phases.prepared = PhaseClock::now();
            const bool publish = !guardScale() || scaleGuard.ready();
            if (solver_flag != NON_LINEAR || !publish)
                phases.valid = false;
            if (publish) {
                pubOdometry(*this, header, phases.timing);
                pubKeyPoses(*this, header);
                pubCameraPose(*this, header);
                pubPointCloud(*this, header);
                pubKeyframe(*this);
                pubTF(*this, header);
            }
            mProcess.unlock();
            if (state_trace.enabled) state_trace.emit();
            if (cost_trace.enabled) cost_trace.emit();
            if (depth_trace.enabled) depth_trace.emit();
            phases.finish();


            // cout << "6" << endl;

            // assert(0);
        }
        // cout << "[processMeasurements]  loop - end" << endl;

        if (! MULTIPLE_THREAD)
            break;

        std::chrono::milliseconds dura(2);
        std::this_thread::sleep_for(dura);
    }
}


void Estimator::initFirstIMUPose(vector<pair<double, Eigen::Vector3d>> &accVector)
{
    printf("init first imu pose\n");
    initFirstPoseFlag = true;
    //return;
    Eigen::Vector3d averAcc(0, 0, 0);
    int n = (int)accVector.size();
    for(size_t i = 0; i < accVector.size(); i++)
    {
        averAcc = averAcc + accVector[i].second;
    }
    averAcc = averAcc / n;
    printf("averge acc %f %f %f\n", averAcc.x(), averAcc.y(), averAcc.z());
    Matrix3d R0 = Utility::g2R(averAcc);
    double yaw = Utility::R2ypr(R0).x();
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
    Rs[0] = R0;
    cout << "init R0 " << endl << Rs[0] << endl;
    //Vs[0] = Vector3d(5, 0, 0);
}

void Estimator::initFirstPose(Eigen::Vector3d p, Eigen::Matrix3d r)
{
    Ps[0] = p;
    Rs[0] = r;
    initP = p;
    initR = r;
}


void Estimator::processIMU(double t, double dt, const Vector3d &linear_acceleration, const Vector3d &angular_velocity)
{
    if (refineScale() && solver_flag == NON_LINEAR && scaleGuard.state() == ScaleGuard::State::Wait)
        startupScale.integrate(dt, acc_0, gyr_0, linear_acceleration, angular_velocity);
    if (!first_imu)
    {
        first_imu = true;
        acc_0 = linear_acceleration;
        gyr_0 = angular_velocity;
    }

    if (!pre_integrations[frame_count])
    {
        pre_integrations[frame_count] = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};
    }
    if (frame_count != 0)
    {
        pre_integrations[frame_count]->push_back(dt, linear_acceleration, angular_velocity);
        if (tmp_pre_integration)
            tmp_pre_integration->push_back(dt, linear_acceleration, angular_velocity);

        dt_buf[frame_count].push_back(dt);
        linear_acceleration_buf[frame_count].push_back(linear_acceleration);
        angular_velocity_buf[frame_count].push_back(angular_velocity);

        int j = frame_count;         
        Vector3d un_acc_0 = Rs[j] * (acc_0 - Bas[j]) - g;
        Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - Bgs[j];
        Rs[j] *= Utility::deltaQ(un_gyr * dt).toRotationMatrix();
        Vector3d un_acc_1 = Rs[j] * (linear_acceleration - Bas[j]) - g;
        Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
        Ps[j] += dt * Vs[j] + 0.5 * dt * dt * un_acc;
        Vs[j] += dt * un_acc;
    }
    acc_0 = linear_acceleration;
    gyr_0 = angular_velocity; 
}

void Estimator::processImage(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, const double header, const cv::Mat &gray)
{


    if (metricGuard() && !motionStart() && solver_flag == INITIAL && frame_count == 0)
        std::fprintf(stderr, "VINS_STARTUP state=KEEP_STILL stamp=%.9f\n", header);
    phases.image = PhaseClock::now();
    // The pose log already includes this image stamp.
    phases.printed = PhaseClock::now();

    ROS_DEBUG("new image coming ------------------------------------------");
    ROS_DEBUG("Adding feature points %lu", image.size());
    if (f_manager.addFeatureCheckParallax(frame_count, image, td))
    {
        marginalization_flag = MARGIN_OLD;
        //printf("keyframe\n");
    }
    else
    {
        marginalization_flag = MARGIN_SECOND_NEW;
        //printf("non-keyframe\n");
    }

    // A prolonged run of non-keyframes keeps the older poses fixed and
    // keeps extending one IMU edge until optimization skips it (>10 s).
    // During online mono+IMU operation, roll the oldest pose out before
    // combining another pair of edges beyond this experimental limit.
    constexpr double kMaxMergedImuSeconds = 1.0;
    if (solver_flag == NON_LINEAR && USE_IMU && !STEREO &&
        frame_count == WINDOW_SIZE && marginalization_flag == MARGIN_SECOND_NEW)
    {
        const double merged_seconds = pre_integrations[frame_count - 1]->sum_dt +
                                      pre_integrations[frame_count]->sum_dt;
        if (merged_seconds >= kMaxMergedImuSeconds - 1e-8) // avoid rounding past 1 s
        {
            marginalization_flag = MARGIN_OLD;
            if (state_trace.enabled)
                std::fprintf(stderr, "VINS_WINDOW_ROLLOVER stamp=%.9f merged_s=%.9g\n",
                             header, merged_seconds);
        }
    }

    ROS_DEBUG("%s", marginalization_flag ? "Non-keyframe" : "Keyframe");
    ROS_DEBUG("Solving %d", frame_count);
    ROS_DEBUG("number of feature: %d", f_manager.getFeatureCount());
    Headers[frame_count] = header;

    // Only initialization consumes this separate history. The online solver
    // uses pre_integrations[] and f_manager, including on non-keyframes.
    if (solver_flag == INITIAL && USE_IMU)
    {
        auto frame = all_image_frame.try_emplace(header, image, header);
        if (frame.second)
        {
            frame.first->second.pre_integration = std::move(tmp_pre_integration);
            tmp_pre_integration.reset(new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]});
        }
    }

    if(ESTIMATE_EXTRINSIC == 2)
    {
        ROS_INFO("calibrating extrinsic param, rotation movement is needed");
        if (frame_count != 0)
        {
            vector<pair<Vector3d, Vector3d>> corres = f_manager.getCorresponding(frame_count - 1, frame_count);
            Matrix3d calib_ric;
            if (initial_ex_rotation.CalibrationExRotation(corres, pre_integrations[frame_count]->delta_q, calib_ric))
            {
                ROS_WARN("initial extrinsic rotation calib success");
                // ROS_WARN_STREAM("initial extrinsic rotation: " << endl << calib_ric);
                ric[0] = calib_ric;
                RIC[0] = calib_ric;
                ESTIMATE_EXTRINSIC = 1;
            }
        }
    }


    if (solver_flag == INITIAL)
    {
        // monocular + IMU initilization
        if (!STEREO && USE_IMU)
        {
            if (frame_count == WINDOW_SIZE)
            {
                bool result = false;
                if(ESTIMATE_EXTRINSIC != 2 && (header - initial_timestamp) > 0.1)
                {
                    result = initialStructure();
                    initial_timestamp = header;   
                }
                if(result)
                {
                    optimization();
                    updateLatestStates();
                    solver_flag = NON_LINEAR;
                    slideWindow();
                    ROS_INFO("Initialization finish!");
                }
                else
                {
                    // A stationary camera may stay in INITIAL for minutes. Keep
                    // only the latest consecutive frames for the next attempt.
                    marginalization_flag = MARGIN_OLD;
                    slideWindow();
                }
            }
        }

        // stereo + IMU initilization
        if(STEREO && USE_IMU)
        {
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
            f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
            if (frame_count == WINDOW_SIZE)
            {
                map<double, ImageFrame>::iterator frame_it;
                int i = 0;
                for (frame_it = all_image_frame.begin(); frame_it != all_image_frame.end(); frame_it++)
                {
                    frame_it->second.R = Rs[i];
                    frame_it->second.T = Ps[i];
                    i++;
                }
                solveGyroscopeBias(all_image_frame, Bgs);
                for (int i = 0; i <= WINDOW_SIZE; i++)
                {
                    pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
                }
                optimization();
                updateLatestStates();
                solver_flag = NON_LINEAR;
                slideWindow();
                ROS_INFO("Initialization finish!");
            }
        }

        // stereo only initilization
        if(STEREO && !USE_IMU)
        {
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
            f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
            optimization();

            if(frame_count == WINDOW_SIZE)
            {
                optimization();
                updateLatestStates();
                solver_flag = NON_LINEAR;
                slideWindow();
                ROS_INFO("Initialization finish!");
            }
        }

        if(frame_count < WINDOW_SIZE)
        {
            frame_count++;
            int prev_frame = frame_count - 1;
            Ps[frame_count] = Ps[prev_frame];
            Vs[frame_count] = Vs[prev_frame];
            Rs[frame_count] = Rs[prev_frame];
            Bas[frame_count] = Bas[prev_frame];
            Bgs[frame_count] = Bgs[prev_frame];
        }

    }
    else
    {
        if(!USE_IMU)
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
        const bool log_depth = depth_trace.enabled && state_trace.enabled &&
            USE_IMU && !STEREO && frame_count == WINDOW_SIZE;
        if (log_depth) depth_trace.begin(header, f_manager, frame_count);
        int weak_seeds = 0;
        if (lowParallaxExperiment() && frame_count == WINDOW_SIZE) {
            // Use the existing starting guess instead of triangulating on a
            // noise-sized baseline. A seed is not a measured scene distance.
            for (auto &track : f_manager.feature) {
                if (track.estimated_depth <= 0 && weakBearingChange(track, Rs, ric[0])) {
                    track.estimated_depth = INIT_DEPTH;
                    ++weak_seeds;
                }
            }
            if (log_depth)
                std::fprintf(stderr, "VINS_WEAK_SEED stamp=%.9f seeds=%d\n", header, weak_seeds);
        }
        f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
        if (guardDepth()) {
            for (auto &track : f_manager.feature) {
                if (track.feature_per_frame.size() >= 2 && !usableDepth(track.estimated_depth)) {
                    track.estimated_depth = INIT_DEPTH;
                    track.solve_flag = 0;
                }
            }
        }
        history.estimates.clear();
        if (useDepthHistory() && scaleGuard.ready() && !gray.empty())
            history.recover(*this, gray, header);
        if (log_depth) depth_trace.snapshot(f_manager, &DepthTrace::Track::triangulated);

        // optimization
        if (state_trace.enabled && USE_IMU && frame_count == WINDOW_SIZE) {
            state_trace.previous = Ps[frame_count - 1];
            state_trace.predicted = Ps[frame_count];
        }
        phases.solve = PhaseClock::now();
        optimization();
        phases.solved = PhaseClock::now();
        // Capture completion here, but do not block publication on ROS logging.
        const auto now = std::chrono::system_clock::now().time_since_epoch();
        phases.timing = {std::chrono::duration<double>(now).count(),
                         phases.solved.since(phases.solve)};
        phases.logged = PhaseClock::now();

        const auto post_start = std::chrono::steady_clock::now();

        set<int> removeIndex;
        outliersRejection(removeIndex);
        if (useDepthHistory() && scaleGuard.state() != ScaleGuard::State::Hold && !gray.empty())
            history.record(*this, gray, header, removeIndex);
        if (useDepthHistory() && scaleGuard.state()==ScaleGuard::State::Wait)
            startupScale.revise(Headers,Ps,Rs,frame_count+1,tic[0]);
        const bool waitingForMotion = startupScale.waiting();
        const bool calibrate = refineScale() && scaleGuard.state() == ScaleGuard::State::Wait &&
            startupScale.sample(header, Ps[frame_count], Rs[frame_count], tic[0],
                                useDepthHistory() ? &Ps[frame_count-1] : nullptr,
                                useDepthHistory() ? &Rs[frame_count-1] : nullptr);
        if (!waitingForMotion && startupScale.waiting())
            std::fprintf(stderr, "VINS_STARTUP state=MORE_MOTION stamp=%.9f\n", header);
        if (state_trace.enabled && USE_IMU && frame_count == WINDOW_SIZE)
            state_trace.capture(header, marginalization_flag == MARGIN_OLD,
                header - Headers[0], f_manager, removeIndex.size(), Ps[frame_count],
                Vs[frame_count], Bas[frame_count], Bgs[frame_count], frame_count);
        if (log_depth) depth_trace.snapshot(f_manager, &DepthTrace::Track::solved, &removeIndex);
        ScaleFrame scaleFrame;
        const bool screen = guardScale() && scaleGuard.state() != ScaleGuard::State::Hold;
        if (screen) scaleFrame.capture(f_manager, frame_count);
        f_manager.removeOutlier(removeIndex);
        if (! MULTIPLE_THREAD)
        {
            featureTracker.removeOutliers(removeIndex);
            predictPtsInNextFrame();
        }
            

        if (failureDetection())
        {
            ROS_WARN("failure detection!");
            failure_occur = 1;
            clearState();
            setParameter();
            ROS_WARN("system reboot!");
            return;
        }

        slideWindow();
        const auto shifted = std::chrono::steady_clock::now();
        phases.shifted = PhaseClock::now();
        f_manager.removeFailures();
        if (log_depth) depth_trace.snapshot(f_manager, &DepthTrace::Track::shifted);
        if (screen) {
            size_t solved = 0;
            auto ids = scaleFrame.retained(f_manager, solved);
            const size_t active = ids.size();
            scaleGuard.observe(header, Bas[frame_count].norm(), scaleFrame.depth,
                               std::move(ids), solved, !refineScale() || startupScale.checked);
            if (calibrate && scaleGuard.state() == ScaleGuard::State::Wait)
                refineStartupWindow(header);
            if (state_trace.enabled || scaleGuard.state() == ScaleGuard::State::Hold)
                std::fprintf(stderr, "VINS_SUPPORT stamp=%.9f active=%zu solved=%zu\n",
                             header, active, solved);
        }
        // prepare output of VINS
        key_poses.clear();
        for (int i = 0; i <= WINDOW_SIZE; i++)
            key_poses.push_back(Ps[i]);

        last_R = Rs[WINDOW_SIZE];
        last_P = Ps[WINDOW_SIZE];
        last_R0 = Rs[0];
        last_P0 = Ps[0];
        updateLatestStates();
        const auto done = std::chrono::steady_clock::now();
        phases.refreshed = PhaseClock::now();
        using Milliseconds = std::chrono::duration<double, std::milli>;
        if (Milliseconds(done - post_start).count() > 20.0)
            ROS_WARN("slow post-solve stamp=%.6f through_slide_ms=%.3f refresh_ms=%.3f",
                     header, Milliseconds(shifted - post_start).count(), Milliseconds(done - shifted).count());
    }  
}

void Estimator::refineStartupWindow(double header)
{
    const auto fit = startupScale.fit();
    std::fprintf(stderr, "VINS_WINDOW start=%.9f decision=%.9f\n", startupScale.windowStart(), header);
    std::fprintf(stderr, "VINS_REFINE stamp=%.9f ratio=%.8f corr=%.6f rms=%.6f scatter=%.6f action=%s\n",
                 header, fit.factor, fit.correlation, fit.rms, fit.scatter,
                 !fit.factor ? "hold" : fit.needsUpdate() ? "adjust" : "keep");
    if (!(fit.factor > 0)) {
        scaleGuard.hold("scale_unobservable");
        return;
    }
    startupScale.checked = true;
    if (!fit.needsUpdate()) return;
    // Scale the camera centres and their velocities around a common origin.
    // The physical IMU-camera lever arm and the IMU samples stay in metres.
    const Vector3d origin = Ps[0] + Rs[0] * tic[0];
    for (int i = 0; i <= frame_count; ++i) {
        const Vector3d omega = pre_integrations[i]->gyr_0 - Bgs[i];
        Ps[i] += (fit.factor - 1.) * (Ps[i] + Rs[i]*tic[0] - origin);
        Vs[i] += (fit.factor - 1.) * (Vs[i] + Rs[i]*omega.cross(tic[0]));
    }
    for (auto &track : f_manager.feature) {
        if (track.estimated_depth <= 0) continue;
        track.estimated_depth *= fit.factor;
        if (!usableDepth(track.estimated_depth)) {
            track.estimated_depth = INIT_DEPTH;
            track.solve_flag = 0;
        }
    }
    // Drop the old linearization. Keep publication gated through the next
    // full solve, including the usual depth, timing and bias checks.
    delete last_marginalization_info;
    last_marginalization_info = nullptr;
    last_marginalization_parameter_blocks.clear();
    startupScale.adjusted = true;
}

bool Estimator::initialStructure()
{
    if (metricGuard()) {
        if (!benchStart.allows(Headers[0] + td)) return false;
        if (!startAnnounced) {
            std::fprintf(stderr, "VINS_STARTUP state=MOVE stamp=%.9f\n", Headers[frame_count]);
            startAnnounced = true;
        }
    }
    TicToc t_sfm;
    //check imu observibility
    {
        map<double, ImageFrame>::iterator frame_it;
        if (all_image_frame.size() != static_cast<size_t>(WINDOW_SIZE + 1))
            return false;
        Vector3d sum_g = Vector3d::Zero();
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            if (!frame_it->second.pre_integration)
                return false;
            double dt = frame_it->second.pre_integration->sum_dt;
            if (!std::isfinite(dt) || dt <= 0.0)
                return false;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            sum_g += tmp_g;
        }
        Vector3d aver_g;
        aver_g = sum_g * 1.0 / ((int)all_image_frame.size() - 1);
        double var = 0;
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            double dt = frame_it->second.pre_integration->sum_dt;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            var += (tmp_g - aver_g).transpose() * (tmp_g - aver_g);
            //cout << "frame g " << tmp_g.transpose() << endl;
        }
        var = sqrt(var / ((int)all_image_frame.size() - 1));
        //ROS_WARN("IMU variation %f!", var);
        if (!std::isfinite(var))
            return false;
        // Low excitation alone does not rule out usable visual parallax.
        if (var < 0.25)
            ROS_DEBUG("Low IMU excitation: %.4f", var);
    }
    // global sfm
    Quaterniond Q[frame_count + 1];
    Vector3d T[frame_count + 1];
    map<int, Vector3d> sfm_tracked_points;
    vector<SFMFeature> sfm_f;
    for (auto &it_per_id : f_manager.feature)
    {
        int imu_j = it_per_id.start_frame - 1;
        SFMFeature tmp_feature;
        tmp_feature.state = false;
        tmp_feature.id = it_per_id.feature_id;
        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            Vector3d pts_j = it_per_frame.point;
            tmp_feature.observation.push_back(make_pair(imu_j, Eigen::Vector2d{pts_j.x(), pts_j.y()}));
        }
        sfm_f.push_back(tmp_feature);
    } 
    Matrix3d relative_R;
    Vector3d relative_T;
    int l;
    if (!relativePose(relative_R, relative_T, l))
    {
        ROS_INFO("Not enough features or parallax; Move device around");
        return false;
    }
    GlobalSFM sfm;
    if(!sfm.construct(frame_count + 1, Q, T, l,
              relative_R, relative_T,
              sfm_f, sfm_tracked_points, guardScale() && guardDepth()))
    {
        ROS_DEBUG("global SFM failed!");
        marginalization_flag = MARGIN_OLD;
        return false;
    }

    //solve pnp for all frame
    map<double, ImageFrame>::iterator frame_it;
    map<int, Vector3d>::iterator it;
    frame_it = all_image_frame.begin( );
    for (int i = 0; frame_it != all_image_frame.end( ); frame_it++)
    {
        // provide initial guess
        cv::Mat r, rvec, t, D, tmp_r;
        if((frame_it->first) == Headers[i])
        {
            frame_it->second.is_key_frame = true;
            frame_it->second.R = Q[i].toRotationMatrix() * RIC[0].transpose();
            frame_it->second.T = T[i];
            i++;
            continue;
        }
        if((frame_it->first) > Headers[i])
        {
            i++;
        }
        Matrix3d R_inital = (Q[i].inverse()).toRotationMatrix();
        Vector3d P_inital = - R_inital * T[i];
        cv::eigen2cv(R_inital, tmp_r);
        cv::Rodrigues(tmp_r, rvec);
        cv::eigen2cv(P_inital, t);

        frame_it->second.is_key_frame = false;
        vector<cv::Point3f> pts_3_vector;
        vector<cv::Point2f> pts_2_vector;
        for (auto &id_pts : frame_it->second.points)
        {
            int feature_id = id_pts.first;
            for (auto &i_p : id_pts.second)
            {
                it = sfm_tracked_points.find(feature_id);
                if(it != sfm_tracked_points.end())
                {
                    Vector3d world_pts = it->second;
                    cv::Point3f pts_3(world_pts(0), world_pts(1), world_pts(2));
                    pts_3_vector.push_back(pts_3);
                    Vector2d img_pts = i_p.second.head<2>();
                    cv::Point2f pts_2(img_pts(0), img_pts(1));
                    pts_2_vector.push_back(pts_2);
                }
            }
        }
        cv::Mat K = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, 1, 0, 0, 0, 1);     
        if(pts_3_vector.size() < 6)
        {
            cout << "pts_3_vector size " << pts_3_vector.size() << endl;
            ROS_DEBUG("Not enough points for solve pnp !");
            return false;
        }
        if (! cv::solvePnP(pts_3_vector, pts_2_vector, K, D, rvec, t, 1))
        {
            ROS_DEBUG("solve pnp fail!");
            return false;
        }
        cv::Rodrigues(rvec, r);
        MatrixXd R_pnp,tmp_R_pnp;
        cv::cv2eigen(r, tmp_R_pnp);
        R_pnp = tmp_R_pnp.transpose();
        MatrixXd T_pnp;
        cv::cv2eigen(t, T_pnp);
        T_pnp = R_pnp * (-T_pnp);
        frame_it->second.R = R_pnp * RIC[0].transpose();
        frame_it->second.T = T_pnp;
    }
    double metric_scale;
    if (!visualInitialAlign((T[frame_count] - T[l]).norm(), metric_scale))
    {
        ROS_INFO("misalign visual structure with IMU");
        return false;
    }

    if (metricGuard()) {
        // Use the SFM camera poses before gravity alignment and IMU lever-arm correction.
        const int seeded = initial_depth::seed(f_manager.feature, sfm_tracked_points, Q, T,
                                               frame_count + 1, metric_scale, kMinSceneDepth, INIT_DEPTH);
        if (state_trace.enabled)
            std::fprintf(stderr, "VINS_SEEDS sfm=%d fallback=%zu\n", seeded,
                         f_manager.feature.size() - seeded);
    } else {
        f_manager.clearDepth();
        f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
    }
    return true;
}

bool Estimator::visualInitialAlign(double reference_span, double &metric_scale)
{
    TicToc t_g;
    VectorXd x;
    //solve scale
    // Alignment modifies the bias and gravity even when it rejects the scale.
    Vector3d trial_bg[WINDOW_SIZE + 1];
    for (int i = 0; i <= WINDOW_SIZE; ++i)
        trial_bg[i] = Bgs[i];
    Vector3d trial_g = g;
    bool result = VisualIMUAlignment(all_image_frame, trial_bg, trial_g, x);
    bool valid = result && trial_g.allFinite() && trial_bg[0].allFinite() && x.allFinite() &&
                 x.size() >= 3 * (WINDOW_SIZE + 1) + 1 && x.tail<1>()(0) > 0.0;
    if (valid && guardScale() && guardDepth()) {
        const double baseline = reference_span * x.tail<1>()(0);
        valid = ScaleGuard::usableBaseline(baseline, kMinSceneDepth, MIN_PARALLAX);
        if (!valid || state_trace.enabled)
            std::fprintf(stderr, "VINS_BASELINE metres=%.9g min_m=%.9g action=%s\n",
                         baseline, kMinSceneDepth * MIN_PARALLAX, valid ? "accept" : "retry");
    }
    if (!valid)
    {
        for (auto it = std::next(all_image_frame.begin()); it != all_image_frame.end(); ++it)
            it->second.pre_integration->repropagate(Vector3d::Zero(), Bgs[0]);
        ROS_DEBUG("solve g failed!");
        return false;
    }
    g = trial_g;
    for (int i = 0; i <= WINDOW_SIZE; ++i)
        Bgs[i] = trial_bg[i];

    // change state
    for (int i = 0; i <= frame_count; i++)
    {
        Matrix3d Ri = all_image_frame[Headers[i]].R;
        Vector3d Pi = all_image_frame[Headers[i]].T;
        Ps[i] = Pi;
        Rs[i] = Ri;
        all_image_frame[Headers[i]].is_key_frame = true;
    }

    double s = (x.tail<1>())(0);
    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
    }
    for (int i = frame_count; i >= 0; i--)
        Ps[i] = s * Ps[i] - Rs[i] * TIC[0] - (s * Ps[0] - Rs[0] * TIC[0]);
    int kv = -1;
    map<double, ImageFrame>::iterator frame_i;
    for (frame_i = all_image_frame.begin(); frame_i != all_image_frame.end(); frame_i++)
    {
        if(frame_i->second.is_key_frame)
        {
            kv++;
            Vs[kv] = frame_i->second.R * x.segment<3>(kv * 3);
        }
    }

    Matrix3d R0 = Utility::g2R(g);
    double yaw = Utility::R2ypr(R0 * Rs[0]).x();
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
    g = R0 * g;
    //Matrix3d rot_diff = R0 * Rs[0].transpose();
    Matrix3d rot_diff = R0;
    for (int i = 0; i <= frame_count; i++)
    {
        Ps[i] = rot_diff * Ps[i];
        Rs[i] = rot_diff * Rs[i];
        Vs[i] = rot_diff * Vs[i];
    }
    // ROS_DEBUG_STREAM("g0     " << g.transpose());
    // ROS_DEBUG_STREAM("my R0  " << Utility::R2ypr(Rs[0]).transpose()); 

    metric_scale = s;
    return true;
}

bool Estimator::relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l)
{
    // find previous frame which contians enough correspondance and parallex with newest frame
    for (int i = 0; i < WINDOW_SIZE; i++)
    {
        vector<pair<Vector3d, Vector3d>> corres;
        corres = f_manager.getCorresponding(i, WINDOW_SIZE);
        if (corres.size() > 20)
        {
            double sum_parallax = 0;
            double average_parallax;
            for (int j = 0; j < int(corres.size()); j++)
            {
                Vector2d pts_0(corres[j].first(0), corres[j].first(1));
                Vector2d pts_1(corres[j].second(0), corres[j].second(1));
                double parallax = (pts_0 - pts_1).norm();
                sum_parallax = sum_parallax + parallax;

            }
            average_parallax = 1.0 * sum_parallax / int(corres.size());
            if (!(average_parallax * 460 > 30)) continue;
            if (guardInitialParallax()) {
                // delta_q[j] takes body bearings at j back to j-1. During
                // mono initialization the window contains consecutive frames.
                Matrix3d body = Matrix3d::Identity();
                for (int j = i + 1; j <= WINDOW_SIZE; ++j) {
                    if (!pre_integrations[j]) return false;
                    const auto &q = pre_integrations[j]->delta_q;
                    if (!q.coeffs().allFinite() || !(q.norm() > 0)) return false;
                    body = (body * q.normalized().toRotationMatrix()).eval();
                }
                const double change = initial_parallax::medianChange(corres, body, ric[0]);
                const bool enough = MIN_PARALLAX > 0 && change >= MIN_PARALLAX;
                if (state_trace.enabled)
                    std::fprintf(stderr, "VINS_PARALLAX stamp=%.9f ref=%d n=%zu raw_px=%.6g median_px=%.6g min_px=%.6g action=%s\n",
                                 Headers[WINDOW_SIZE], i, corres.size(), average_parallax * FOCAL_LENGTH,
                                 change * FOCAL_LENGTH, MIN_PARALLAX * FOCAL_LENGTH, enough ? "try" : "skip");
                if (!enough) continue;
            }
            if (m_estimator.solveRelativeRT(corres, relative_R, relative_T))
            {
                l = i;
                ROS_DEBUG("average_parallax %f choose l %d and newest frame to triangulate the whole structure", average_parallax * 460, l);
                return true;
            }
        }
    }
    return false;
}

void Estimator::vector2double()
{
    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        // cout << Ps[i].x() << " " << Ps[i].y() << " " << Ps[i].z() << endl;
        // cout << "--------" << endl;

        para_Pose[i][0] = Ps[i].x();
        para_Pose[i][1] = Ps[i].y();
        para_Pose[i][2] = Ps[i].z();
        Quaterniond q{Rs[i]};
        para_Pose[i][3] = q.x();
        para_Pose[i][4] = q.y();
        para_Pose[i][5] = q.z();
        para_Pose[i][6] = q.w();

        if(USE_IMU)
        {
            para_SpeedBias[i][0] = Vs[i].x();
            para_SpeedBias[i][1] = Vs[i].y();
            para_SpeedBias[i][2] = Vs[i].z();

            para_SpeedBias[i][3] = Bas[i].x();
            para_SpeedBias[i][4] = Bas[i].y();
            para_SpeedBias[i][5] = Bas[i].z();

            para_SpeedBias[i][6] = Bgs[i].x();
            para_SpeedBias[i][7] = Bgs[i].y();
            para_SpeedBias[i][8] = Bgs[i].z();
        }
    }

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        para_Ex_Pose[i][0] = tic[i].x();
        para_Ex_Pose[i][1] = tic[i].y();
        para_Ex_Pose[i][2] = tic[i].z();
        Quaterniond q{ric[i]};
        para_Ex_Pose[i][3] = q.x();
        para_Ex_Pose[i][4] = q.y();
        para_Ex_Pose[i][5] = q.z();
        para_Ex_Pose[i][6] = q.w();
    }


    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        para_Feature[i][0] = dep(i);

    para_Td[0][0] = td;
}

void Estimator::double2vector()
{
    Vector3d origin_R0 = Utility::R2ypr(Rs[0]);
    Vector3d origin_P0 = Ps[0];

    if (failure_occur)
    {
        origin_R0 = Utility::R2ypr(last_R0);
        origin_P0 = last_P0;
        failure_occur = 0;
    }

    if(USE_IMU)
    {
        Vector3d origin_R00 = Utility::R2ypr(Quaterniond(para_Pose[0][6],
                                                          para_Pose[0][3],
                                                          para_Pose[0][4],
                                                          para_Pose[0][5]).toRotationMatrix());
        double y_diff = origin_R0.x() - origin_R00.x();
        //TODO
        Matrix3d rot_diff = Utility::ypr2R(Vector3d(y_diff, 0, 0));
        if (abs(abs(origin_R0.y()) - 90) < 1.0 || abs(abs(origin_R00.y()) - 90) < 1.0)
        {
            ROS_DEBUG("euler singular point!");
            rot_diff = Rs[0] * Quaterniond(para_Pose[0][6],
                                           para_Pose[0][3],
                                           para_Pose[0][4],
                                           para_Pose[0][5]).toRotationMatrix().transpose();
        }

        for (int i = 0; i <= WINDOW_SIZE; i++)
        {

            Rs[i] = rot_diff * Quaterniond(para_Pose[i][6], para_Pose[i][3], para_Pose[i][4], para_Pose[i][5]).normalized().toRotationMatrix();
            
            Ps[i] = rot_diff * Vector3d(para_Pose[i][0] - para_Pose[0][0],
                                    para_Pose[i][1] - para_Pose[0][1],
                                    para_Pose[i][2] - para_Pose[0][2]) + origin_P0;


                Vs[i] = rot_diff * Vector3d(para_SpeedBias[i][0],
                                            para_SpeedBias[i][1],
                                            para_SpeedBias[i][2]);

                Bas[i] = Vector3d(para_SpeedBias[i][3],
                                  para_SpeedBias[i][4],
                                  para_SpeedBias[i][5]);

                Bgs[i] = Vector3d(para_SpeedBias[i][6],
                                  para_SpeedBias[i][7],
                                  para_SpeedBias[i][8]);
            
        }
    }
    else
    {
        for (int i = 0; i <= WINDOW_SIZE; i++)
        {
            Rs[i] = Quaterniond(para_Pose[i][6], para_Pose[i][3], para_Pose[i][4], para_Pose[i][5]).normalized().toRotationMatrix();
            
            Ps[i] = Vector3d(para_Pose[i][0], para_Pose[i][1], para_Pose[i][2]);
        }
    }

    if(USE_IMU)
    {
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            tic[i] = Vector3d(para_Ex_Pose[i][0],
                              para_Ex_Pose[i][1],
                              para_Ex_Pose[i][2]);
            ric[i] = Quaterniond(para_Ex_Pose[i][6],
                                 para_Ex_Pose[i][3],
                                 para_Ex_Pose[i][4],
                                 para_Ex_Pose[i][5]).normalized().toRotationMatrix();
        }
    }

    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        dep(i) = para_Feature[i][0];
    f_manager.setDepth(dep);

    if(USE_IMU)
        td = para_Td[0][0];

}

bool Estimator::failureDetection()
{
    return false;
    if (f_manager.last_track_num < 2)
    {
        ROS_INFO(" little feature %d", f_manager.last_track_num);
        //return true;
    }
    if (Bas[WINDOW_SIZE].norm() > 2.5)
    {
        ROS_INFO(" big IMU acc bias estimation %f", Bas[WINDOW_SIZE].norm());
        return true;
    }
    if (Bgs[WINDOW_SIZE].norm() > 1.0)
    {
        ROS_INFO(" big IMU gyr bias estimation %f", Bgs[WINDOW_SIZE].norm());
        return true;
    }
    /*
    if (tic(0) > 1)
    {
        ROS_INFO(" big extri param estimation %d", tic(0) > 1);
        return true;
    }
    */
    Vector3d tmp_P = Ps[WINDOW_SIZE];
    if ((tmp_P - last_P).norm() > 5)
    {
        //ROS_INFO(" big translation");
        //return true;
    }
    if (abs(tmp_P.z() - last_P.z()) > 1)
    {
        //ROS_INFO(" big z translation");
        //return true; 
    }
    Matrix3d tmp_R = Rs[WINDOW_SIZE];
    Matrix3d delta_R = tmp_R.transpose() * last_R;
    Quaterniond delta_Q(delta_R);
    double delta_angle;
    delta_angle = acos(delta_Q.w()) * 2.0 / 3.14 * 180.0;
    if (delta_angle > 50)
    {
        ROS_INFO(" big delta_angle ");
        //return true;
    }
    return false;
}

void Estimator::optimization()
{
    TicToc t_whole, t_prepare;
    vector2double();

    ceres::Problem problem;
    ceres::LossFunction *loss_function = nullptr;
    // Projection sensitivity to translation grows as 1/depth. Cap the
    // leverage of close, potentially noisy landmarks in the online solve.
    // Reuse exactly the same weights when marginalizing this solve.
    std::map<int,ceres::LossFunction *> nearLosses;
    auto visualLoss = [&](const FeaturePerId &f) -> ceres::LossFunction * {
        if (motionStart() && scaleGuard.ready()) {
            auto found = nearLosses.find(f.feature_id);
            if (found != nearLosses.end()) return found->second;
        }
        if (!loss_function) loss_function = new ceres::HuberLoss(1.);
        return loss_function;
    };
    for (int i = 0; i < frame_count + 1; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Pose[i], SIZE_POSE, local_parameterization);
        if(USE_IMU)
            problem.AddParameterBlock(para_SpeedBias[i], SIZE_SPEEDBIAS);
    }
    if(!USE_IMU)
        problem.SetParameterBlockConstant(para_Pose[0]);

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Ex_Pose[i], SIZE_POSE, local_parameterization);
        if ((ESTIMATE_EXTRINSIC && frame_count == WINDOW_SIZE && Vs[0].norm() > 0.2) || openExEstimation)
        {
            //ROS_INFO("estimate extinsic param");
            openExEstimation = 1;
        }
        else
        {
            //ROS_INFO("fix extinsic param");
            problem.SetParameterBlockConstant(para_Ex_Pose[i]);
        }
    }
    problem.AddParameterBlock(para_Td[0], 1);

    if (!ESTIMATE_TD || Vs[0].norm() < 0.2)
        problem.SetParameterBlockConstant(para_Td[0]);

    if (last_marginalization_info && last_marginalization_info->valid)
    {
        // construct new marginlization_factor
        MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
        problem.AddResidualBlock(marginalization_factor, NULL,
                                 last_marginalization_parameter_blocks);
    }
    if(USE_IMU)
    {
        for (int i = 0; i < frame_count; i++)
        {
            int j = i + 1;
            if (pre_integrations[j]->sum_dt > 10.0)
                continue;
            IMUFactor* imu_factor = new IMUFactor(pre_integrations[j]);
            problem.AddResidualBlock(imu_factor, NULL, para_Pose[i], para_SpeedBias[i], para_Pose[j], para_SpeedBias[j]);
        }
    }

    const bool hold_weak = lowParallaxExperiment() && solver_flag == NON_LINEAR &&
                           frame_count == WINDOW_SIZE;
    const bool guarded = hold_weak && guardDepth();
    // setDepth marks even constant parameters as solved. Keep unsolved
    // seeds distinct until they have actually been free in a solve.
    std::vector<FeaturePerId *> held_seeds;
    int held_depths = 0;
    int f_m_cnt = 0;
    int feature_index = -1;
    for (auto &it_per_id : f_manager.feature)
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();
        if (it_per_id.used_num < 4)
            continue;
 
        ++feature_index;
        if (motionStart() && scaleGuard.ready() && it_per_id.estimated_depth < .5) {
            const double weight = std::max(.1,it_per_id.estimated_depth) / .5;
            nearLosses[it_per_id.feature_id] = new ceres::ScaledLoss(
                new ceres::HuberLoss(1.), weight*weight, ceres::TAKE_OWNERSHIP);
        }

        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
        
        Vector3d pts_i = it_per_id.feature_per_frame[0].point;

        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            if (imu_i != imu_j)
            {
                Vector3d pts_j = it_per_frame.point;
                ProjectionTwoFrameOneCamFactor *f_td = new ProjectionTwoFrameOneCamFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                problem.AddResidualBlock(f_td, visualLoss(it_per_id), para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]);
            }

            if(STEREO && it_per_frame.is_stereo)
            {                
                Vector3d pts_j_right = it_per_frame.pointRight;
                if(imu_i != imu_j)
                {
                    ProjectionTwoFrameTwoCamFactor *f = new ProjectionTwoFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                    problem.AddResidualBlock(f, visualLoss(it_per_id), para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]);
                }
                else
                {
                    ProjectionOneFrameTwoCamFactor *f = new ProjectionOneFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                    problem.AddResidualBlock(f, visualLoss(it_per_id), para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]);
                }
               
            }
            f_m_cnt++;
        }
        if (hold_weak && weakBearingChange(it_per_id, Rs, ric[0])) {
            if (guarded && it_per_id.solve_flag == 0 &&
                history.constrain(problem, it_per_id.feature_id, para_Feature[feature_index]))
                continue;
            problem.SetParameterBlockConstant(para_Feature[feature_index]);
            if (guarded && it_per_id.solve_flag == 0)
                held_seeds.push_back(&it_per_id);
            ++held_depths;
        } else if (guarded && it_per_id.solve_flag == 1 &&
                   usableDepth(it_per_id.estimated_depth)) {
            problem.AddResidualBlock(new DepthStepCost(it_per_id.estimated_depth, startupScale.adjusted),
                                     nullptr, para_Feature[feature_index]);
        }
    }
    if (hold_weak && depth_trace.enabled && state_trace.enabled)
        std::fprintf(stderr, "VINS_WEAK_HOLD stamp=%.9f held=%d used=%d\n",
                     Headers[frame_count], held_depths, feature_index + 1);

    ROS_DEBUG("visual measurement count: %d", f_m_cnt);
    //printf("prepare for ceres: %f \n", t_prepare.toc());

    ceres::Solver::Options options;

    if (USE_GPU_CERES)
        // std::cout << "1" << endl;
        options.dense_linear_algebra_library_type = ceres::CUDA;
    else
        // std::cout << "2" << endl;
        options.linear_solver_type = ceres::DENSE_SCHUR;

    //options.num_threads = 2;
    options.trust_region_strategy_type = ceres::DOGLEG;
    options.max_num_iterations = NUM_ITERATIONS;
    //options.use_explicit_schur_complement = true;
    //options.minimizer_progress_to_stdout = true;
    //options.use_nonmonotonic_steps = true;


    const double online_budget = marginalization_flag == MARGIN_OLD
        ? SOLVER_TIME * 4.0 / 5.0 : SOLVER_TIME;
    const bool refine = refineScale();
    options.max_solver_time_in_seconds = scaleGuard.solveBudget(online_budget, refine);
    TicToc t_solver;
    ceres::Solver::Summary summary;
    if (cost_trace.enabled && state_trace.enabled && USE_IMU &&
        solver_flag == NON_LINEAR && frame_count == WINDOW_SIZE) {
        const CostBreakdown before(problem);
        ceres::Solve(options, &problem, &summary);
        const CostBreakdown after(problem);
        cost_trace.record(Headers[frame_count], before, after, summary);
    } else {
        ceres::Solve(options, &problem, &summary);
    }
    if (guardScale()) {
        // Ceres iteration 0 evaluates the initial state; it is not a step.
        const int last = summary.iterations.empty() ? -1 : summary.iterations.back().iteration;
        scaleGuard.checkSolve(refine, summary.IsSolutionUsable(),
                              summary.termination_type == ceres::NO_CONVERGENCE,
                              last, options.max_num_iterations);
    }
    if (state_trace.enabled && USE_IMU && solver_flag == NON_LINEAR && frame_count == WINDOW_SIZE) {
        state_trace.initial_cost = summary.initial_cost;
        state_trace.final_cost = summary.final_cost;
        state_trace.termination = static_cast<int>(summary.termination_type);
        state_trace.iterations = static_cast<int>(summary.iterations.size());
        state_trace.prior = last_marginalization_info && last_marginalization_info->valid;
        state_trace.max_imu_s = 0;
        state_trace.skipped = 0;
        for (int j = 1; j <= frame_count; ++j) {
            const double dt = pre_integrations[j]->sum_dt;
            state_trace.max_imu_s = std::max(state_trace.max_imu_s, dt);
            if (dt > 10.0) ++state_trace.skipped; // Match this solver's existing test.
        }
    }
    //cout << summary.BriefReport() << endl;
    ROS_DEBUG("Iterations : %d", static_cast<int>(summary.iterations.size()));
    //printf("solver costs: %f \n", t_solver.toc());

    double2vector();
    if (guarded) {
        for (auto *seed : held_seeds) seed->solve_flag = 0;
        if (!history.estimates.empty()) history.validate(*this);
        for (auto &track : f_manager.feature) {
            if (track.feature_per_frame.size() >= 4 && !usableDepth(track.estimated_depth))
                track.solve_flag = 2;
        }
    }
    //printf("frame_count: %d \n", frame_count);

    if(frame_count < WINDOW_SIZE)
        return;
    
    TicToc t_whole_marginalization;
    if (marginalization_flag == MARGIN_OLD)
    {
        MarginalizationInfo *marginalization_info = new MarginalizationInfo();
        vector2double();

        if (last_marginalization_info && last_marginalization_info->valid)
        {
            vector<int> drop_set;
            for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)
            {
                if (last_marginalization_parameter_blocks[i] == para_Pose[0] ||
                    last_marginalization_parameter_blocks[i] == para_SpeedBias[0])
                    drop_set.push_back(i);
            }
            // construct new marginlization_factor
            MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                           last_marginalization_parameter_blocks,
                                                                           drop_set);
            marginalization_info->addResidualBlockInfo(residual_block_info);
        }

        if(USE_IMU)
        {
            if (pre_integrations[1]->sum_dt < 10.0)
            {
                IMUFactor* imu_factor = new IMUFactor(pre_integrations[1]);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(imu_factor, NULL,
                                                                           vector<double *>{para_Pose[0], para_SpeedBias[0], para_Pose[1], para_SpeedBias[1]},
                                                                           vector<int>{0, 1});
                marginalization_info->addResidualBlockInfo(residual_block_info);
            }
        }

        {
            int feature_index = -1;
            for (auto &it_per_id : f_manager.feature)
            {
                it_per_id.used_num = it_per_id.feature_per_frame.size();
                if (it_per_id.used_num < 4)
                    continue;

                ++feature_index;

                int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
                if (imu_i != 0 || (guarded && it_per_id.solve_flag == 2))
                    continue;

                Vector3d pts_i = it_per_id.feature_per_frame[0].point;

                for (auto &it_per_frame : it_per_id.feature_per_frame)
                {
                    imu_j++;
                    if(imu_i != imu_j)
                    {
                        Vector3d pts_j = it_per_frame.point;
                        ProjectionTwoFrameOneCamFactor *f_td = new ProjectionTwoFrameOneCamFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                        ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f_td, visualLoss(it_per_id),
                                                                                        vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]},
                                                                                        vector<int>{0, 3});
                        marginalization_info->addResidualBlockInfo(residual_block_info);
                    }
                    if(STEREO && it_per_frame.is_stereo)
                    {
                        Vector3d pts_j_right = it_per_frame.pointRight;
                        if(imu_i != imu_j)
                        {
                            ProjectionTwoFrameTwoCamFactor *f = new ProjectionTwoFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, visualLoss(it_per_id),
                                                                                           vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]},
                                                                                           vector<int>{0, 4});
                            marginalization_info->addResidualBlockInfo(residual_block_info);
                        }
                        else
                        {
                            ProjectionOneFrameTwoCamFactor *f = new ProjectionOneFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, visualLoss(it_per_id),
                                                                                           vector<double *>{para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]},
                                                                                           vector<int>{2});
                            marginalization_info->addResidualBlockInfo(residual_block_info);
                        }
                    }
                }
            }
        }

        TicToc t_pre_margin;
        marginalization_info->preMarginalize();
        ROS_DEBUG("pre marginalization %f ms", t_pre_margin.toc());
        
        TicToc t_margin;
        marginalization_info->marginalize();
        ROS_DEBUG("marginalization %f ms", t_margin.toc());

        std::unordered_map<long, double *> addr_shift;
        for (int i = 1; i <= WINDOW_SIZE; i++)
        {
            addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
            if(USE_IMU)
                addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
        }
        for (int i = 0; i < NUM_OF_CAM; i++)
            addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];

        addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];

        vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);

        if (last_marginalization_info)
        {
            delete last_marginalization_info;
            last_marginalization_info = nullptr;
        }
        last_marginalization_info = marginalization_info;
        last_marginalization_parameter_blocks = parameter_blocks;
        
    }
    else
    {
        if (last_marginalization_info &&
            std::count(std::begin(last_marginalization_parameter_blocks), std::end(last_marginalization_parameter_blocks), para_Pose[WINDOW_SIZE - 1]))
        {

            MarginalizationInfo *marginalization_info = new MarginalizationInfo();
            vector2double();
            if (last_marginalization_info && last_marginalization_info->valid)
            {
                vector<int> drop_set;
                for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)
                {
                    assert(last_marginalization_parameter_blocks[i] != para_SpeedBias[WINDOW_SIZE - 1]);
                    if (last_marginalization_parameter_blocks[i] == para_Pose[WINDOW_SIZE - 1])
                        drop_set.push_back(i);
                }
                // construct new marginlization_factor
                MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                               last_marginalization_parameter_blocks,
                                                                               drop_set);

                marginalization_info->addResidualBlockInfo(residual_block_info);
            }

            TicToc t_pre_margin;
            ROS_DEBUG("begin marginalization");
            marginalization_info->preMarginalize();
            ROS_DEBUG("end pre marginalization, %f ms", t_pre_margin.toc());

            TicToc t_margin;
            ROS_DEBUG("begin marginalization");
            marginalization_info->marginalize();
            ROS_DEBUG("end marginalization, %f ms", t_margin.toc());
            
            std::unordered_map<long, double *> addr_shift;
            for (int i = 0; i <= WINDOW_SIZE; i++)
            {
                if (i == WINDOW_SIZE - 1)
                    continue;
                else if (i == WINDOW_SIZE)
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
                    if(USE_IMU)
                        addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
                }
                else
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i];
                    if(USE_IMU)
                        addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i];
                }
            }
            for (int i = 0; i < NUM_OF_CAM; i++)
                addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];

            addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];

            
            vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);
            if (last_marginalization_info)
            {
                delete last_marginalization_info;
                last_marginalization_info = nullptr;
            }
            last_marginalization_info = marginalization_info;
            last_marginalization_parameter_blocks = parameter_blocks;
            
        }
    }
    //printf("whole marginalization costs: %f \n", t_whole_marginalization.toc());
    //printf("whole time for ceres: %f \n", t_whole.toc());
}

void Estimator::slideWindow()
{
    TicToc t_margin;
    if (solver_flag == NON_LINEAR && !all_image_frame.empty())
    {
        all_image_frame.clear();
        tmp_pre_integration.reset();
    }
    if (marginalization_flag == MARGIN_OLD)
    {
        double t_0 = Headers[0];
        back_R0 = Rs[0];
        back_P0 = Ps[0];
        if (frame_count == WINDOW_SIZE)
        {
            for (int i = 0; i < WINDOW_SIZE; i++)
            {
                Headers[i] = Headers[i + 1];
                Rs[i].swap(Rs[i + 1]);
                Ps[i].swap(Ps[i + 1]);
                if(USE_IMU)
                {
                    std::swap(pre_integrations[i], pre_integrations[i + 1]);

                    dt_buf[i].swap(dt_buf[i + 1]);
                    linear_acceleration_buf[i].swap(linear_acceleration_buf[i + 1]);
                    angular_velocity_buf[i].swap(angular_velocity_buf[i + 1]);

                    Vs[i].swap(Vs[i + 1]);
                    Bas[i].swap(Bas[i + 1]);
                    Bgs[i].swap(Bgs[i + 1]);
                }
            }
            Headers[WINDOW_SIZE] = Headers[WINDOW_SIZE - 1];
            Ps[WINDOW_SIZE] = Ps[WINDOW_SIZE - 1];
            Rs[WINDOW_SIZE] = Rs[WINDOW_SIZE - 1];

            if(USE_IMU)
            {
                Vs[WINDOW_SIZE] = Vs[WINDOW_SIZE - 1];
                Bas[WINDOW_SIZE] = Bas[WINDOW_SIZE - 1];
                Bgs[WINDOW_SIZE] = Bgs[WINDOW_SIZE - 1];

                delete pre_integrations[WINDOW_SIZE];
                pre_integrations[WINDOW_SIZE] = nullptr;
                pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

                dt_buf[WINDOW_SIZE].clear();
                linear_acceleration_buf[WINDOW_SIZE].clear();
                angular_velocity_buf[WINDOW_SIZE].clear();
            }

            if (solver_flag == INITIAL)
                all_image_frame.erase(all_image_frame.begin(), all_image_frame.upper_bound(t_0));
            slideWindowOld();
        }
    }
    else
    {
        if (frame_count == WINDOW_SIZE)
        {
            Headers[frame_count - 1] = Headers[frame_count];
            Ps[frame_count - 1] = Ps[frame_count];
            Rs[frame_count - 1] = Rs[frame_count];

            if(USE_IMU)
            {
                for (unsigned int i = 0; i < dt_buf[frame_count].size(); i++)
                {
                    double tmp_dt = dt_buf[frame_count][i];
                    Vector3d tmp_linear_acceleration = linear_acceleration_buf[frame_count][i];
                    Vector3d tmp_angular_velocity = angular_velocity_buf[frame_count][i];

                    // Only the newest slot is replayed when dropping a non-keyframe.
                    // Slot WINDOW_SIZE-1 can only stay in place or shift left. After
                    // initialization the solver needs its integrated state, not
                    // another unbounded copy of every raw sample while stationary.
                    auto *merged = pre_integrations[frame_count - 1];
                    if (solver_flag == NON_LINEAR)
                        merged->propagate(tmp_dt, tmp_linear_acceleration, tmp_angular_velocity);
                    else
                    {
                        merged->push_back(tmp_dt, tmp_linear_acceleration, tmp_angular_velocity);
                        dt_buf[frame_count - 1].push_back(tmp_dt);
                        linear_acceleration_buf[frame_count - 1].push_back(tmp_linear_acceleration);
                        angular_velocity_buf[frame_count - 1].push_back(tmp_angular_velocity);
                    }
                }

                Vs[frame_count - 1] = Vs[frame_count];
                Bas[frame_count - 1] = Bas[frame_count];
                Bgs[frame_count - 1] = Bgs[frame_count];

                delete pre_integrations[WINDOW_SIZE];
                pre_integrations[WINDOW_SIZE] = nullptr;
                pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

                dt_buf[WINDOW_SIZE].clear();
                linear_acceleration_buf[WINDOW_SIZE].clear();
                angular_velocity_buf[WINDOW_SIZE].clear();
            }
            slideWindowNew();
        }
    }
}

void Estimator::slideWindowNew()
{
    sum_of_front++;
    f_manager.removeFront(frame_count);
}

void Estimator::slideWindowOld()
{
    sum_of_back++;

    bool shift_depth = solver_flag == NON_LINEAR ? true : false;
    if (shift_depth)
    {
        Matrix3d R0, R1;
        Vector3d P0, P1;
        R0 = back_R0 * ric[0];
        R1 = Rs[0] * ric[0];
        P0 = back_P0 + back_R0 * tic[0];
        P1 = Ps[0] + Rs[0] * tic[0];
        f_manager.removeBackShiftDepth(R0, P0, R1, P1, guardScale() && guardDepth());
        if (guardDepth()) {
            for (auto &track : f_manager.feature) {
                if (track.solve_flag != 2 && !usableDepth(track.estimated_depth)) {
                    track.estimated_depth = -1.0;
                    track.solve_flag = 0;
                }
            }
        }
    }
    else
        f_manager.removeBack();
}


void Estimator::getPoseInWorldFrame(Eigen::Matrix4d &T)
{
    T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = Rs[frame_count];
    T.block<3, 1>(0, 3) = Ps[frame_count];
}

void Estimator::getPoseInWorldFrame(int index, Eigen::Matrix4d &T)
{
    T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = Rs[index];
    T.block<3, 1>(0, 3) = Ps[index];
}

void Estimator::predictPtsInNextFrame()
{
    //printf("predict pts in next frame\n");
    if(frame_count < 2)
        return;
    // predict next pose. Assume constant velocity motion
    Eigen::Matrix4d curT, prevT, nextT;
    getPoseInWorldFrame(curT);
    getPoseInWorldFrame(frame_count - 1, prevT);
    nextT = curT * (prevT.inverse() * curT);
    map<int, Eigen::Vector3d> predictPts;

    for (auto &it_per_id : f_manager.feature)
    {
        if(it_per_id.estimated_depth > 0)
        {
            int firstIndex = it_per_id.start_frame;
            int lastIndex = it_per_id.start_frame + it_per_id.feature_per_frame.size() - 1;
            //printf("cur frame index  %d last frame index %d\n", frame_count, lastIndex);
            if((int)it_per_id.feature_per_frame.size() >= 2 && lastIndex == frame_count)
            {
                double depth = it_per_id.estimated_depth;
                Vector3d pts_j = ric[0] * (depth * it_per_id.feature_per_frame[0].point) + tic[0];
                Vector3d pts_w = Rs[firstIndex] * pts_j + Ps[firstIndex];
                Vector3d pts_local = nextT.block<3, 3>(0, 0).transpose() * (pts_w - nextT.block<3, 1>(0, 3));
                Vector3d pts_cam = ric[0].transpose() * (pts_local - tic[0]);
                int ptsIndex = it_per_id.feature_id;
                predictPts[ptsIndex] = pts_cam;
            }
        }
    }
    featureTracker.setPrediction(predictPts);
    //printf("estimator output %d predict pts\n",(int)predictPts.size());
}

double Estimator::reprojectionError(Matrix3d &Ri, Vector3d &Pi, Matrix3d &rici, Vector3d &tici,
                                 Matrix3d &Rj, Vector3d &Pj, Matrix3d &ricj, Vector3d &ticj, 
                                 double depth, Vector3d &uvi, Vector3d &uvj)
{
    Vector3d pts_w = Ri * (rici * (depth * uvi) + tici) + Pi;
    Vector3d pts_cj = ricj.transpose() * (Rj.transpose() * (pts_w - Pj) - ticj);
    Vector2d residual = (pts_cj / pts_cj.z()).head<2>() - uvj.head<2>();
    double rx = residual.x();
    double ry = residual.y();
    return sqrt(rx * rx + ry * ry);
}

void Estimator::outliersRejection(set<int> &removeIndex)
{
    //return;
    int feature_index = -1;
    for (auto &it_per_id : f_manager.feature)
    {
        double err = 0;
        int errCnt = 0;
        it_per_id.used_num = it_per_id.feature_per_frame.size();
        if (it_per_id.used_num < 4)
            continue;
        feature_index ++;
        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
        Vector3d pts_i = it_per_id.feature_per_frame[0].point;
        double depth = it_per_id.estimated_depth;
        if (guardDepth() && !usableDepth(depth)) {
            removeIndex.insert(it_per_id.feature_id);
            continue;
        }
        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            if (imu_i != imu_j)
            {
                Vector3d pts_j = it_per_frame.point;             
                double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                    Rs[imu_j], Ps[imu_j], ric[0], tic[0],
                                                    depth, pts_i, pts_j);
                err += tmp_error;
                errCnt++;
                //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
            }
            // need to rewrite projecton factor.........
            if(STEREO && it_per_frame.is_stereo)
            {
                
                Vector3d pts_j_right = it_per_frame.pointRight;
                if(imu_i != imu_j)
                {            
                    double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                        Rs[imu_j], Ps[imu_j], ric[1], tic[1],
                                                        depth, pts_i, pts_j_right);
                    err += tmp_error;
                    errCnt++;
                    //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
                }
                else
                {
                    double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                        Rs[imu_j], Ps[imu_j], ric[1], tic[1],
                                                        depth, pts_i, pts_j_right);
                    err += tmp_error;
                    errCnt++;
                    //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
                }       
            }
        }
        double ave_err = err / errCnt;
        if(ave_err * FOCAL_LENGTH > 3)
            removeIndex.insert(it_per_id.feature_id);

    }
}

void Estimator::fastPredictIMU(double t, Eigen::Vector3d linear_acceleration, Eigen::Vector3d angular_velocity)
{
    double dt = t - latest_time;
    latest_time = t;
    Eigen::Vector3d un_acc_0 = latest_Q * (latest_acc_0 - latest_Ba) - g;
    Eigen::Vector3d un_gyr = 0.5 * (latest_gyr_0 + angular_velocity) - latest_Bg;
    latest_Q = latest_Q * Utility::deltaQ(un_gyr * dt);
    Eigen::Vector3d un_acc_1 = latest_Q * (linear_acceleration - latest_Ba) - g;
    Eigen::Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
    latest_P = latest_P + dt * latest_V + 0.5 * dt * dt * un_acc;
    latest_V = latest_V + dt * un_acc;
    latest_acc_0 = linear_acceleration;
    latest_gyr_0 = angular_velocity;
}

void Estimator::updateLatestStates()
{
    mPropagate.lock();
    latest_time = Headers[frame_count] + td;
    if (guardScale()) {
        allowPropagation = scaleGuard.ready();
        propagationBase = latest_time;
    }
    latest_P = Ps[frame_count];
    latest_Q = Rs[frame_count];
    latest_V = Vs[frame_count];
    latest_Ba = Bas[frame_count];
    latest_Bg = Bgs[frame_count];
    latest_acc_0 = acc_0;
    latest_gyr_0 = gyr_0;
    mBuf.lock();
    queue<pair<double, Eigen::Vector3d>> tmp_accBuf = accBuf;
    queue<pair<double, Eigen::Vector3d>> tmp_gyrBuf = gyrBuf;
    mBuf.unlock();
    while(!tmp_accBuf.empty())
    {
        double t = tmp_accBuf.front().first;
        Eigen::Vector3d acc = tmp_accBuf.front().second;
        Eigen::Vector3d gyr = tmp_gyrBuf.front().second;
        fastPredictIMU(t, acc, gyr);
        tmp_accBuf.pop();
        tmp_gyrBuf.pop();
    }
    mPropagate.unlock();
}
