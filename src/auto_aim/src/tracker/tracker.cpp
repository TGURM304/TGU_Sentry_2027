#include "tracker/tracker.hpp"
#include "solver/armor_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <opencv2/calib3d.hpp>

namespace auto_aim {
    namespace {
        struct MatchCandidate {
            std::size_t track_index;
            std::size_t armor_index;
            double distance_squared;
        };

        double squared_distance(const cv::Vec3d &left, const cv::Vec3d &right) {
            const auto difference = left - right;
            return difference.dot(difference);
        }

        double rotation_difference(const cv::Vec3d &left, const cv::Vec3d &right) {
            cv::Matx33d first, second;
            cv::Rodrigues(left, first);
            cv::Rodrigues(right, second);
            const cv::Matx33d difference = first.t() * second;
            const double cosine = (difference(0, 0) + difference(1, 1) + difference(2, 2) - 1) / 2;
            return std::acos(std::clamp(cosine, -1.0, 1.0));
        }

        double aim_score(const TrackedTarget &target) {
            const auto &p = target.filtered_position_camera_m;
            const double horizontal = std::hypot(p[0], p[1]);
            if (p[0] <= 0 || horizontal <= 1e-6) return INFINITY;
            const double yaw = std::atan2(p[1], p[0]);
            const double pitch = std::atan2(p[2], horizontal);
            return yaw * yaw + pitch * pitch;
        }

        bool finite_transform(const TrackerFrameTransform &transform) {
            const auto finite = [](double value) { return std::isfinite(value); };
            return std::all_of(std::begin(transform.rotation_reference_imu.val),
                               std::end(transform.rotation_reference_imu.val), finite) &&
                   std::all_of(std::begin(transform.rotation_imu_camera.val),
                               std::end(transform.rotation_imu_camera.val), finite) &&
                   std::all_of(std::begin(transform.position_imu_camera_m.val),
                               std::end(transform.position_imu_camera_m.val), finite);
        }
    } // namespace

    Tracker::Tracker(TrackerConfig config) : config_(config) {
        if (!std::isfinite(config_.max_match_distance_m) || config_.max_match_distance_m <= 0 ||
            config_.confirmation_duration.count() <= 0 || config_.lost_timeout.count() <= 0 ||
            !std::isfinite(config_.position_gain) || config_.position_gain <= 0 ||
            config_.position_gain > 1 || !std::isfinite(config_.velocity_smoothing) ||
            config_.velocity_smoothing < 0 || config_.velocity_smoothing > 1 ||
            !std::isfinite(config_.center_innovation_margin_m) ||
            config_.center_innovation_margin_m < 0 ||
            !std::isfinite(config_.max_velocity_mps) || config_.max_velocity_mps <= 0 ||
            !std::isfinite(config_.switch_margin_m) || config_.switch_margin_m < 0 ||
            !std::isfinite(config_.switch_margin_rad) || config_.switch_margin_rad < 0 ||
            config_.switch_hold.count() <= 0 || !std::isfinite(config_.max_angular_rate_radps) ||
            config_.max_angular_rate_radps <= 0)
            throw std::invalid_argument("Invalid tracker thresholds or filter gains");
    }

    void Tracker::reset() {
        tracks_.clear();
        selected_track_id_.reset();
        pending_switch_id_.reset();
        connection_id_.reset();
        last_frame_at_.reset();
    }

    void Tracker::rebase(const TrackerFrameTransform &previous,
                         const TrackerFrameTransform &current) {
        if (!finite_transform(previous) || !finite_transform(current))
            throw std::invalid_argument("Tracker transform must contain finite values");

        const cv::Matx33d previous_rotation =
                previous.rotation_reference_imu * previous.rotation_imu_camera;
        const cv::Vec3d previous_origin =
                previous.rotation_reference_imu * previous.position_imu_camera_m;
        const cv::Matx33d current_rotation =
                current.rotation_reference_imu * current.rotation_imu_camera;
        const cv::Vec3d current_origin =
                current.rotation_reference_imu * current.position_imu_camera_m;
        for (auto &track: tracks_) {
            const cv::Vec3d position_camera =
                    previous_rotation.t() * (track.position_reference_m - previous_origin);
            track.position_reference_m = current_rotation * position_camera + current_origin;
            // 坐标切换期间缺少可靠的相机运动速度，重新从后续观测估计
            track.velocity_reference_mps = {0, 0, 0};
        }
    }

    TrackerResult Tracker::update(const std::vector<ArmorPose> &armors,
                                  TrackerClock::time_point captured_at, std::uint64_t connection_id,
                                  const TrackerFrameTransform &transform) {
        if (!finite_transform(transform))
            throw std::invalid_argument("Tracker transform must contain finite values");
        if (connection_id_ != connection_id || (last_frame_at_ && captured_at < *last_frame_at_))
            reset();
        connection_id_ = connection_id;
        last_frame_at_ = captured_at;

        const cv::Matx33d rotation_reference_camera =
                transform.rotation_reference_imu * transform.rotation_imu_camera;
        const cv::Vec3d origin_reference_m =
                transform.rotation_reference_imu * transform.position_imu_camera_m;
        const auto to_reference = [&](const cv::Vec3d &position_camera_m) {
            return rotation_reference_camera * position_camera_m + origin_reference_m;
        };
        const auto to_camera = [&](const cv::Vec3d &position_reference_m) {
            return rotation_reference_camera.t() * (position_reference_m - origin_reference_m);
        };
        const auto rotation_reference_armor = [&](const cv::Vec3d &rotation_vector) {
            cv::Matx33d rotation_camera_armor;
            cv::Rodrigues(rotation_vector, rotation_camera_armor);
            return rotation_reference_camera * rotation_camera_armor;
        };

        std::erase_if(tracks_, [this, captured_at](const Track &track) {
            return captured_at - track.target.last_observed_at >= config_.lost_timeout;
        });
        for (auto &track: tracks_) {
            const double elapsed =
                    std::chrono::duration<double>(captured_at - track.last_updated_at).count();
            track.position_reference_m += track.velocity_reference_mps * elapsed;
            track.last_updated_at = captured_at;
            track.matched = false;
            track.matched_armor_index.reset();
            track.target.observed = false;
        }

        std::vector<bool> armor_matched(armors.size(), false);
        std::vector<cv::Vec3d> observations_reference(armors.size());
        std::vector<MatchCandidate> candidates;
        const double max_distance_squared =
                config_.max_match_distance_m * config_.max_match_distance_m;
        for (std::size_t armor_index = 0; armor_index < armors.size(); ++armor_index) {
            const auto &armor = armors[armor_index];
            observations_reference[armor_index] = to_reference(armor.position_camera_m);
            for (std::size_t track_index = 0; track_index < tracks_.size(); ++track_index) {
                const auto &track = tracks_[track_index];
                const auto &previous = track.target.last_armor;
                if (armor.detection.label != previous.detection.label ||
                    armor.detection.color != previous.detection.color)
                    continue;
                const double distance_squared = squared_distance(
                    observations_reference[armor_index], track.position_reference_m);
                if (distance_squared <= max_distance_squared)
                    candidates.push_back({track_index, armor_index, distance_squared});
            }
        }
        std::sort(candidates.begin(), candidates.end(), [](const auto &left, const auto &right) {
            if (left.distance_squared != right.distance_squared)
                return left.distance_squared < right.distance_squared;
            if (left.track_index != right.track_index) return left.track_index < right.track_index;
            return left.armor_index < right.armor_index;
        });
        for (const auto &candidate: candidates) {
            auto &track = tracks_[candidate.track_index];
            if (track.matched || armor_matched[candidate.armor_index]) continue;
            track.matched = true;
            track.matched_armor_index = candidate.armor_index;
            armor_matched[candidate.armor_index] = true;
            ArmorPose observed = armors[candidate.armor_index];
            if (observed.alternative &&
                observed.alternative->reprojection_rms_px <= observed.reprojection_rms_px + 1.0 &&
                rotation_difference(track.target.last_armor.rotation_vector,
                                    observed.alternative->rotation_vector) <
                rotation_difference(track.target.last_armor.rotation_vector,
                                    observed.rotation_vector)) {
                static_cast<PoseEstimate &>(observed) = *observed.alternative;
            }
            observed.alternative.reset();
            const auto residual =
                    to_reference(observed.position_camera_m) - track.position_reference_m;
            const double since_observation =
                    std::chrono::duration<double>(captured_at - track.target.last_observed_at).count();
            track.position_reference_m += config_.position_gain * residual;
            if (since_observation > 0)
                track.velocity_reference_mps =
                    (1.0 - config_.velocity_smoothing) * track.velocity_reference_mps +
                    config_.velocity_smoothing / since_observation * residual;
            const double speed = cv::norm(track.velocity_reference_mps);
            if (speed > config_.max_velocity_mps)
                track.velocity_reference_mps *= config_.max_velocity_mps / speed;
            cv::Matx33d observed_rotation_reference =
                rotation_reference_armor(observed.rotation_vector);
            cv::Matx33d previous_rotation_reference = track.has_rotation_reference_armor
                ? track.rotation_reference_armor
                : rotation_reference_armor(track.target.last_armor.rotation_vector);
            cv::Vec3d relative_rotation;
            cv::Rodrigues(previous_rotation_reference.t() * observed_rotation_reference,
                          relative_rotation);
            const double angle = cv::norm(relative_rotation);
            const double limit = config_.max_angular_rate_radps * std::max(0.0, since_observation);
            if (angle > limit) {
                cv::Matx33d step;
                cv::Rodrigues(relative_rotation * (limit / angle), step);
                observed_rotation_reference = previous_rotation_reference * step;
            }
            const cv::Matx33d observed_rotation_camera =
                rotation_reference_camera.t() * observed_rotation_reference;
            cv::Rodrigues(observed_rotation_camera, observed.rotation_vector);
            if (observed.yaw_camera_rad || track.target.last_armor.yaw_camera_rad)
                observed.yaw_camera_rad = face_yaw_camera(observed_rotation_camera);
            track.rotation_reference_armor = observed_rotation_reference;
            track.has_rotation_reference_armor = true;
            track.target.last_armor = std::move(observed);
            track.target.last_observed_at = captured_at;
            track.target.observed = true;
            if (track.target.state == TrackState::temporarily_lost ||
                captured_at - track.first_observed_at >= config_.confirmation_duration)
                track.target.state = TrackState::tracking;
        }

        std::erase_if(tracks_, [](Track &track) {
            if (track.matched) return false;
            if (track.target.state == TrackState::detecting) return true;
            track.target.state = TrackState::temporarily_lost;
            return false;
        });
        for (std::size_t index = 0; index < armors.size(); ++index) {
            if (armor_matched[index]) continue;
            Track track;
            track.target.track_id = next_track_id_++;
            track.target.last_armor = armors[index];
            track.target.last_armor.alternative.reset();
            track.target.last_observed_at = captured_at;
            track.target.observed = true;
            track.first_observed_at = captured_at;
            track.last_updated_at = captured_at;
            track.position_reference_m = observations_reference[index];
            track.rotation_reference_armor = rotation_reference_armor(
                armors[index].rotation_vector);
            track.has_rotation_reference_armor = true;
            track.matched = true;
            track.matched_armor_index = index;
            tracks_.push_back(std::move(track));
        }

        for (auto &track: tracks_) {
            track.target.filtered_position_camera_m = to_camera(track.position_reference_m);
            track.target.velocity_camera_mps =
                    rotation_reference_camera.t() * track.velocity_reference_mps;
        }

        const auto selected =
                std::find_if(tracks_.begin(), tracks_.end(), [this](const Track &track) {
                    return selected_track_id_ && track.target.track_id == *selected_track_id_;
                });
        if (selected == tracks_.end()) selected_track_id_.reset();
        const auto best = std::min_element(
            tracks_.begin(), tracks_.end(), [](const Track &left, const Track &right) {
                const bool left_available =
                        left.target.observed && left.target.state == TrackState::tracking;
                const bool right_available =
                        right.target.observed && right.target.state == TrackState::tracking;
                if (left_available != right_available) return left_available;
                if (left.target.filtered_position_camera_m[0] !=
                    right.target.filtered_position_camera_m[0])
                    return left.target.filtered_position_camera_m[0] <
                           right.target.filtered_position_camera_m[0];
                return aim_score(left.target) < aim_score(right.target);
            });
        auto challenger = tracks_.end();
        if (selected != tracks_.end()) {
            for (auto candidate = tracks_.begin(); candidate != tracks_.end(); ++candidate) {
                if (!candidate->target.observed ||
                    candidate->target.state != TrackState::tracking ||
                    candidate->target.track_id == selected_track_id_)
                    continue;
                const bool has_advantage = !selected->target.observed ||
                    candidate->target.filtered_position_camera_m[0] +
                        config_.switch_margin_m <
                        selected->target.filtered_position_camera_m[0] ||
                    aim_score(candidate->target) + config_.switch_margin_rad *
                        config_.switch_margin_rad < aim_score(selected->target);
                if (has_advantage &&
                    (challenger == tracks_.end() ||
                     aim_score(candidate->target) < aim_score(challenger->target)))
                    challenger = candidate;
            }
        }
        if (best != tracks_.end() && best->target.observed &&
            best->target.state == TrackState::tracking) {
            if (!selected_track_id_) {
                selected_track_id_ = best->target.track_id;
                pending_switch_id_.reset();
            } else if (challenger != tracks_.end()) {
                if (pending_switch_id_ != challenger->target.track_id) {
                    pending_switch_id_ = challenger->target.track_id;
                    pending_switch_at_ = captured_at;
                } else if (captured_at - pending_switch_at_ >= config_.switch_hold) {
                    selected_track_id_ = challenger->target.track_id;
                    pending_switch_id_.reset();
                }
            } else {
                pending_switch_id_.reset();
            }
        } else {
            pending_switch_id_.reset();
        }

        TrackerResult result;
        result.targets.reserve(tracks_.size());
        result.observed_armors = armors;
        for (const auto &track: tracks_) {
            result.targets.push_back(track.target);
            if (track.matched_armor_index)
                result.observed_armors[*track.matched_armor_index] = track.target.last_armor;
        }
        result.selected_track_id = selected_track_id_;
        return result;
    }
} // namespace auto_aim
