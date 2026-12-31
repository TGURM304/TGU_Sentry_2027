#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace world_model {

struct AlignmentConfig {
    bool enabled;
    double xy, degrees, coarse, fine, ratio, margin;
    int64_t cells, frames;
    int occupied_threshold = 50;
};

class InitialAlignment {
    static constexpr double rad = std::numbers::pi / 180;
    struct Match {
        cv::Point delta;
        double angle = 0, score = -1;
        cv::Mat scores;
    };

    static double wrap(double angle) { return std::remainder(angle, 2 * std::numbers::pi); }

public:
    InitialAlignment(const cv::Mat &pixels, double resolution, AlignmentConfig config)
        : cfg_(config), res_(resolution) {
        if (!cfg_.enabled) return;
        if (!(cfg_.xy >= res_ && cfg_.xy / res_ <= 64 && cfg_.degrees > 0 && cfg_.degrees <= 180 &&
              cfg_.coarse >= 1 && cfg_.coarse <= 6 && cfg_.fine >= 0.1 && cfg_.fine <= cfg_.coarse &&
              cfg_.ratio > 0 && cfg_.ratio <= 1 && cfg_.margin > 0 && cfg_.margin < 1 &&
              cfg_.cells >= 3 && cfg_.frames >= 2))
            throw std::invalid_argument("初始校准参数无效");
        // 将 PGM 翻到栅格坐标，分别记录障碍似然和已知占据
        cv::Mat mask;
        cv::flip(pixels == 100, mask, 0);
        mask.convertTo(occupied_, CV_32F, 1.0 / 255);
        cv::distanceTransform(255 - mask, field_, cv::DIST_L2, cv::DIST_MASK_PRECISE);
        cv::exp(field_.mul(field_) * (-0.5 * std::pow(res_ / 0.075, 2)), field_);
        cv::flip(pixels == 255, mask, 0);
        field_.setTo(0, mask);
    }

    void reset() { count_ = 0; }
    int64_t confirmations() const { return count_; }

    bool update(const nav_msgs::msg::OccupancyGrid &local, cv::Point2d base,
                cv::Point2d seed, double heading) {
        score_value = 0;
        const auto &m = local.info;
        const cv::Mat data = cv::Mat(local.data).reshape(1, m.height);
        cv::Mat obstacle, free;
        cv::compare(data, cfg_.occupied_threshold, obstacle, cv::CMP_GE);
        obstacle.convertTo(obstacle, CV_32F, 1.0 / 255);
        cv::inRange(data, 0, cfg_.occupied_threshold - 1, free);
        free.convertTo(free, CV_32F, 1.0 / 255);
        const double scale = m.resolution / res_;
        const auto moments = cv::moments(obstacle);
        const double area = moments.m00 * scale * scale;
        if (area < cfg_.cells) return reject("局部图有效障碍格不足");
        // 两个主方向都需要足够的跨度，单面墙不能约束沿墙平移
        const double f = m.resolution * m.resolution / moments.m00;
        const double a = moments.mu20 * f, b = moments.mu02 * f;
        if (a + b - std::hypot(a - b, 2 * moments.mu11 * f) < 0.045)
            return reject("局部图几何退化");

        const int n = std::floor(cfg_.xy / res_ + 1e-5);
        const int r = std::ceil(scale * std::hypot(m.width, m.height) / 2) + 1;
        const cv::Size size(2 * r + 1, 2 * r + 1);
        if (seed.x < 0 || seed.y < 0 || seed.x >= field_.cols * res_ || seed.y >= field_.rows * res_)
            return reject("建图起点越界");
        const cv::Point center(int(seed.x / res_), int(seed.y / res_));
        const cv::Rect roi(center.x - r - n, center.y - r - n, size.width + 2*n, size.height + 2*n);
        if ((roi & cv::Rect(cv::Point(), field_.size())) != roi) return reject("预设地图边界不足");
        const auto &o = m.origin.position;
        const cv::Point2d rel((o.x - base.x + m.resolution / 2) / res_,
                              (o.y - base.y + m.resolution / 2) / res_);
        // 对各个角度分别计算整张平移得分图，奖励障碍重合，惩罚空地冲突
        auto evaluate = [&](Match &match) {
            const double angle = match.angle;
            const double c = std::cos(heading + angle), s = std::sin(heading + angle);
            const cv::Matx23d affine(c * scale, -s * scale, r + seed.x/res_ - center.x - 0.5 + c*rel.x - s*rel.y,
                                     s * scale,  c * scale, r + seed.y/res_ - center.y - 0.5 + s*rel.x + c*rel.y);
            cv::Mat hits, clear, score, conflicts;
            cv::warpAffine(obstacle, hits, affine, size);
            cv::warpAffine(free, clear, affine, size);
            const double weight = cv::sum(hits)[0];
            if (weight < 0.7 * area) return;
            cv::matchTemplate(field_(roi), hits, score, cv::TM_CCORR);
            cv::matchTemplate(occupied_(roi), clear, conflicts, cv::TM_CCORR);
            score = (score - 0.5 * conflicts) / weight;
            cv::Point p;
            cv::minMaxLoc(score, nullptr, &match.score, nullptr, &p);
            match.delta = p - cv::Point(n,n);
            match.scores = score;
        };
        // 先平滑再降采样，避免丢失只有一格宽的障碍
        if (scale < 1) {
            cv::GaussianBlur(obstacle, obstacle, {}, 0.45 / scale);
            cv::GaussianBlur(free, free, {}, 0.45 / scale);
        }
        // 整圈只采一次正负 180 度，各方向独立计算，保留完整平移得分用于歧义检查
        const int steps = std::ceil(cfg_.degrees / cfg_.coarse);
        const double step = cfg_.degrees * rad / steps;
        std::vector<Match> matches(2 * steps + (cfg_.degrees < 180));
        for (int i = 0; i < int(matches.size()); ++i) matches[i].angle = (i - steps) * step;
        auto search = [&](int begin) {
            if (begin == int(matches.size())) return;
            cv::parallel_for_(cv::Range(begin, matches.size()), [&](const cv::Range &range) {
                for (int i = range.start; i < range.end; ++i) evaluate(matches[i]);
            }, 4);
            std::ranges::sort(matches, std::greater{}, &Match::score);
        };
        search(0);
        // 在三个分离的航向峰附近精搜，不能只细化第一名
        const int coarse_count = matches.size();
        std::vector<double> peaks;
        const int half = std::ceil(step / (2 * cfg_.fine * rad));
        for (int i = 0; i < coarse_count && peaks.size() < 3; ++i) {
            const double peak = matches[i].angle;
            if (std::ranges::any_of(peaks, [&](double a) { return std::abs(wrap(a - peak)) < 1.5 * step; }))
                continue;
            peaks.push_back(peak);
            for (int j = -half; j <= half; ++j) {
                if (!j) continue;
                const double angle = wrap(peak + j * step / (2 * half));
                if (std::abs(angle) <= cfg_.degrees * rad) matches.emplace_back().angle = angle;
            }
        }
        search(coarse_count);
        const auto &best = matches.front();
        score_value = best.score;
        if (best.score < cfg_.ratio) return reject("栅格重合度不足");
        for (const auto &candidate : matches) {
            if (candidate.score < best.score - cfg_.margin) break;
            if (std::abs(wrap(candidate.angle - best.angle)) >= 7 * rad)
                return reject("存在多组相似匹配");
            for (int y = -n; y <= n; ++y) {
                for (int x = -n; x <= n; ++x) {
                    if (candidate.scores.at<float>(y+n, x+n) < best.score - cfg_.margin) continue;
                    if (cv::norm(cv::Point(x,y) - best.delta) * res_ >= 0.25)
                        return reject("存在多组相似匹配");
                }
            }
        }
        const cv::Point2d delta = cv::Point2d(best.delta) * res_;
        if (count_ && (cv::norm(shift - delta) > 0.08 || std::abs(wrap(yaw - best.angle)) > 2 * rad)) reset();
        ++count_;
        shift += (delta - shift) * (1.0 / count_);
        yaw = wrap(yaw + wrap(best.angle - yaw) / count_);
        reason = "等待连续确认";
        return count_ >= cfg_.frames;
    }

    cv::Point2d shift;
    double yaw = 0, score_value = 0;
    const char *reason = "等待局部图";

private:
    bool reject(const char *why) {
        reason = why;
        reset();
        return false;
    }

    AlignmentConfig cfg_;
    double res_;
    cv::Mat field_, occupied_;
    int64_t count_ = 0;
};
}  // namespace world_model
