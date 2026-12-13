/**
 * @file odometry.cpp
 * @brief 编排启动、惯性传播、激光校正和地图提交。
 */
#include "zlio/odometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "preparation.hpp"
#include "zlio/state.hpp"

namespace zlio {
    namespace {
        /// 将倾角、速度与零偏不确定度搬到新误差图表，为位置和航向建立新规范先验。
        Mat15 warmCovariance(const Estimate &previous, const Mat3 &rotation, const Vec3 &yaw_gradient,
                             const Config &config) {
            Mat15 retained = Mat15::Zero();
            retained.block < 3, 3 > (3, 3) = rotation - Vec3::UnitZ() * yaw_gradient.transpose();
            retained.block < 3, 3 > (6, 6) = rotation;
            retained.block < 3, 3 > (9, 9) = rotation;
            retained.block < 3, 3 > (12, 12) = rotation;
            Mat15 covariance = retained * previous.covariance * retained.transpose();
            const double gauge_variance = config.initialization.registration.initial_state_variance;
            covariance.topLeftCorner<3, 3>().diagonal().setConstant(gauge_variance);
            covariance(5, 5) += gauge_variance;
            return .5 * (covariance + covariance.transpose()).eval();
        }
    } // namespace

    /// 构造拥有独立职责的估计组件。
    Odometry::Odometry(Config config, InputBufferLimits limits)
        : config_(normalizeConfig(std::move(config))),
          input_(config_, limits),
          initializer_(config_),
          sampler_(config_.sampling),
          observations_(std::make_unique<Preparation>(config_)),
          map_(config_.map),
          linearizer_(config_.association_threads),
          gravity_(0, 0, -config_.gravity) {
    }

    /// 释放估计会话及其工作区。
    Odometry::~Odometry() = default;

    /// 校验独立输出采样分辨率。
    void Odometry::setOutputResolution(double resolution) {
        if (!std::isfinite(resolution) || resolution < 0 || (resolution > 0 && resolution < 1e-4))
            throw std::invalid_argument("output cloud resolution must be zero or at least 0.1 mm");
        observations_->setOutputResolution(resolution);
        output_resolution_ = resolution;
    }

    /// 建立新的 odom 规范，保留运动状态并从连续惯性历史恢复处理。
    bool Odometry::resetWarm() {
        if (!initialized_ || !input_.imus().covers(filter_.state().time))
            return false;
        const Estimate previous = filter_.estimate();
        State state = previous.state;
        const Mat3 rotation = state.pose.rotation.toRotationMatrix();
        // 绕世界重力轴去掉航向，不改变 IMU 系中的重力方向；X 轴近竖直时使用 Y 轴。
        const bool use_x = rotation.col(0).head<2>().squaredNorm() > 1e-12;
        const Vec3 heading = rotation.col(use_x ? 0 : 1);
        const double yaw =
                use_x ? std::atan2(heading.y(), heading.x()) : std::atan2(-heading.x(), heading.y());
        const Vec3 yaw_gradient(-heading.z() * heading.x() / heading.head<2>().squaredNorm(),
                                -heading.z() * heading.y() / heading.head<2>().squaredNorm(), 1.);
        const Mat3 world_rotation = Eigen::AngleAxisd(-yaw, Vec3::UnitZ()).toRotationMatrix();
        state.pose.rotation =
                (Eigen::Quaterniond(Eigen::AngleAxisd(-yaw, Vec3::UnitZ())) * state.pose.rotation)
                .normalized();
        state.pose.position.setZero();
        state.velocity = world_rotation * state.velocity;
        ErrorStateFilter next_filter;
        next_filter.reset(state, warmCovariance(previous, world_rotation, yaw_gradient, config_));
        auto next = std::make_unique<Preparation>(config_);
        next->setOutputResolution(output_resolution_);
        // 先准备和校验替代状态，再清理旧地图；重置时刻仍保留真实 IMU 插值支撑。
        input_.restartTracking(state.time);
        linearizer_.beginUpdate(0);
        map_.clear();
        observations_ = std::move(next);
        trajectory_ = Trajectory();
        sampler_ = AdaptiveSampler(config_.sampling);
        filter_ = std::move(next_filter);
        degraded_ = false;
        anchor_.reset();
        failure_.clear();
        return_rate_ = 0;
        confirmations_ = 0;
        initialization_time_ = state.time;
        return true;
    }

    /// 接收惯性测量并尝试推进启动会话。
    void Odometry::addImu(const Imu &sample) {
        if (!input_.addImu(sample))
            return;
        if (!initialized_)
            tryInitialize();
    }

    /// 接收雷达回波并尝试推进启动会话。
    void Odometry::addScan(Scan scan) {
        input_.addScan(std::move(scan));
        if (!initialized_)
            tryInitialize();
    }

    /// 返回已提交后验或启动边界的时间。
    std::optional<Time> Odometry::posteriorWatermark() const {
        return initialized_ ? std::optional<Time>(filter_.state().time) : input_.startupBoundary();
    }

    /// 安装启动会话生成的导航估计与种子地图。
    void Odometry::acceptInitialization(const InitializationResult &result, Time end) {
        if (result.map.empty())
            throw std::logic_error("initialization handover requires an accepted seed map");
        filter_.reset(result.estimate.state, result.estimate.covariance);
        gravity_ = result.gravity;
        map_.insert(result.map);
        initialized_ = true;
        initialization_time_ = end;
        input_.start(end);
    }

    /// 依次处理具有完整惯性覆盖的启动扫描。
    void Odometry::tryInitialize() {
        while (auto packet = input_.takeStartup()) {
            const auto boundary = input_.startupBoundary();
            if (!boundary) {
                if (packet->end < input_.imus().samples().front().time)
                    continue;
                input_.advanceStartup(packet->end);
                continue;
            }
            if (packet->end > *boundary) {
                const auto bundle = input_.startupImus(packet->end);
                auto &points = packet->points;
                points.erase(
                    std::remove_if(points.begin(), points.end(),
                                   [&](const Point &point) { return point.time <= *boundary; }),
                    points.end());
                if (points.empty())
                    continue;
                if (auto result = initializer_.add(points, packet->end, bundle)) {
                    acceptInitialization(*result, packet->end);
                    return;
                }
                input_.advanceStartup(packet->end);
            } else {
                input_.advanceStartup(*boundary);
            }
        }
    }

    /// 顺序积分惯性区间并保存对应的名义轨迹。
    void Odometry::predictTo(Time time) {
        const auto &history = input_.imus();
        const auto &samples = history.samples();
        Imu left = history.at(filter_.state().time);
        auto next = std::upper_bound(samples.begin(), samples.end(), left.time,
                                     [](Time stamp, const Imu &sample) { return stamp < sample.time; });
        while (left.time < time) {
            const Imu right = next != samples.end() && next->time <= time ? *next++ : history.at(time);
            trajectory_.append(filter_.predict(left, right, gravity_, config_.noise));
            left = right;
        }
    }

    // 只保留校正前的惯性预测，候选匹配不能反馈到下一次恢复搜索
    void Odometry::hold(const Estimate &previous, const Estimate &prediction) {
        if (!anchor_) anchor_ = previous;
        const auto &t = config_.tracking;
        const Time start = anchor_->state.time;
        const Time rotation_end = start + nanoseconds(t.imu_rotation_timeout_s);
        const Time motion_end = std::min(rotation_end, start + nanoseconds(t.imu_translation_timeout_s));
        State state = prediction.state;
        const Time end = state.time;
        auto poseAtLimit = [&](Time limit) -> Pose {
            if (limit == start) return anchor_->state.pose;
            if (limit <= previous.state.time) return previous.state.pose;
            for (const auto &segment : trajectory_)
                if (segment.start().time <= limit && limit <= segment.end().time)
                    return segment.at(limit);
            throw std::logic_error("missing inertial trajectory at recovery limit");
        };
        if (end > rotation_end) state.pose.rotation = poseAtLimit(rotation_end).rotation;
        if (end > motion_end) {
            state.pose.position = poseAtLimit(motion_end).position;
            state.velocity.setZero();
        }
        filter_.reset(state, end <= motion_end ? prediction.covariance : previous.covariance);
        trajectory_ = Trajectory();
        initialization_time_ = end;
        degraded_ = true;
    }

    FrameResult Odometry::process(Time end, Time earliest) {
        const Time observation_begin = input_.consumed();
        const Estimate previous = filter_.estimate();
        predictTo(end);
        const Time begin =
                std::max({
                    end - nanoseconds(config_.window.maximum_interval), initialization_time_,
                    input_.imus().minimumTime().value_or(initialization_time_)
                });
        const Vec6 curvature = trajectory_.curvature(input_.imus(), filter_.state(), begin);
        auto sampled = observations_->build(input_.points(end), filter_.state(), trajectory_,
                                            {initialization_time_, input_.consumed()}, sampler_);
        UpdateResult update;
        Linearization last_observation;
        State last_linearization;
        const Estimate prediction = filter_.estimate();
        const Pose &predicted_pose = prediction.state.pose;
        // 每个有界观测区间只融合一次，不用点数替代几何信息判断。
        {
            linearizer_.beginUpdate(sampled.update.size());
            update = filter_.update(
                [&](const State &state, const Mat15 &covariance) {
                    last_linearization = state;
                    last_observation = linearizer_.linearize(sampled.update, map_, state, covariance);
                    // 观测校正与时间采样使用同一份信息。
                    return last_observation;
                },
                config_.maximum_iterations, config_.convergence_tolerance);
        }
        // 末轮检查通过前，滤波器中的校正只是候选，不能进入轨迹或体素地图
        const auto &candidate = filter_.state().pose;
        // 用采样前的新回波速率识别大面积遮挡，退化期间不降低基准
        const double rate = sampled.new_returns / seconds(end - observation_begin);
        const double ratio = return_rate_ > 0 ? rate / return_rate_ : 1.;
        const double distance = (candidate.position - predicted_pose.position).norm();
        const double angle = candidate.rotation.angularDistance(predicted_pose.rotation);
        const char *reason = nullptr;
        if (end < earliest) reason = "观测超时";
        else if (!(rate > 0)) reason = "无新增回波";
        else if (!update.accepted) reason = "滤波更新失败";
        else if (!std::isfinite(distance + angle)) reason = "位姿非有限";
        const bool hard = reason || last_observation.count < 35 || ratio < 0.03;
        const auto &t = config_.tracking;
        if (!reason && ratio < (degraded_ ? t.recovery_return_ratio : t.minimum_return_ratio))
            reason = "有效回波骤降";
        if (!reason && (distance >= t.max_translation_m || angle >= t.max_rotation_rad))
            reason = "位姿校正过大";
        FrameResult result;
        if (!reason)
            reason = linearizer_.rejection(sampled.update, last_observation,
                                           last_linearization.pose.position, degraded_, result.plane_rms);
        // 同一恢复窗口内比较相对惯性预测的偏差，避免把真实运动当成跳变
        if (!reason && degraded_) {
            const Pose delta{candidate.rotation * predicted_pose.rotation.conjugate(),
                             candidate.position - predicted_pose.position};
            if (!confirmations_) first_correction_ = delta;
            else if ((delta.position - first_correction_.position).norm() >= .5 * t.max_translation_m ||
                     delta.rotation.angularDistance(first_correction_.rotation) >= .5 * t.max_rotation_rad)
                reason = "恢复校正不一致";
        }
        const bool good = !reason;
        if (!good) {
            confirmations_ = 0;
        } else if (degraded_) {
            if (confirmations_++ == 0) confirmation_begin_ = end;
            if (confirmations_ >= static_cast<unsigned>(t.recovery_frames) &&
                end - confirmation_begin_ >= nanoseconds(t.recovery_duration_s))
                degraded_ = false;
        }
        const bool accepted = good && !degraded_;
        if (accepted) {
            anchor_.reset();
            failure_.clear();
            // 限制短时间片内密集回波对基准的影响
            return_rate_ = return_rate_ > 0
                ? 0.95 * return_rate_ + 0.05 * std::min(rate, 2 * return_rate_) : rate;
            Pose correction;
            correction.rotation = filter_.state().pose.rotation * predicted_pose.rotation.conjugate();
            correction.position =
                    filter_.state().pose.position - correction.rotation * predicted_pose.position;

            trajectory_.correct(input_.consumed(), correction);
            observations_->commit(&correction);
            map_.insert(sampled.merge, filter_.estimate());
        } else if (!hard && !degraded_ && !anchor_) {
            // 单次弱约束只保留惯性预测供下次匹配，不发布、不写图
            anchor_ = previous;
            filter_.reset(prediction.state, prediction.covariance);
            initialization_time_ = end;
        } else {
            if (reason && !degraded_) {
                failure_ = std::string(reason) + "，匹配点 " + std::to_string(last_observation.count)
                    + "，回波比 " + std::to_string(ratio) + "，校正 " + std::to_string(distance)
                    + " m / " + std::to_string(angle) + " rad";
            }
            hold(previous, prediction);
        }
        double next_interval = config_.window.maximum_interval;
        if (accepted) {
            const Mat15 chart = priorErrorJacobian(filter_.state(), last_linearization);
            const Mat6 info =
                    (chart.transpose() * last_observation.information * chart).topLeftCorner<6, 6>();
            next_interval = observationInterval(filter_.state(), info, last_observation.count,
                                                curvature, config_.window);
        }
        input_.advance(end, next_interval);
        const Time oldest = end - nanoseconds(config_.window.maximum_interval);
        trajectory_.discardBefore(oldest);
        result.rotation_correction = angle;
        result.estimate = filter_.estimate();
        result.angular_velocity = input_.imus().at(end).angular_velocity;
        result.begin = observation_begin;
        if (accepted) result.cloud = std::move(sampled.output);
        result.matches = last_observation.count;
        result.lidar_updated = accepted;
        return result;
    }

    /// 依次处理已到齐的观测时间片。
    std::vector<FrameResult> Odometry::processAvailable(bool flush, Time earliest) {
        std::vector<FrameResult> results;
        if (!initialized_) return results;
        while (auto end = input_.nextEnd(flush))
            results.push_back(process(*end, earliest));
        // 全部回波被量程过滤时没有观测端点，不能让惯性积分跨越整个盲区
        const Time newest = input_.imus().samples().back().time;
        if (newest - input_.consumed() > nanoseconds(3 * config_.window.maximum_interval)) {
            failure_ = "回波中断";
            confirmations_ = 0;
            const Estimate previous = filter_.estimate();
            predictTo(newest);
            const Estimate prediction = filter_.estimate();
            hold(previous, prediction);
            input_.restartTracking(newest);
        }
        return results;
    }
} // namespace zlio
