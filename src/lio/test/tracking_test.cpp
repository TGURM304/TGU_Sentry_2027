#include <gtest/gtest.h>
#include "zlio/odometry.hpp"

namespace {
    using namespace zlio;
    enum class View { Room, Wall, Sparse, Covered, Other };

    // 参考上游 frontend/test/integration/initialization_test.cpp 的静止三平面
    Scan room(Time end, View view) {
        if (view == View::Covered) return {{Vec3(0.04, 0, 0), end, 0}};
        Scan points;
        const double offset = view == View::Other ? 1.0 : 0;
        for (int i = -20; i <= 20; ++i)
            for (int j = -20; j <= 20; ++j) {
                if (view == View::Sparse && (41 * i + j) % 10 != 0) continue;
                points.push_back({Vec3(4 + offset, .1 * i, .1 * j)});
                if (view == View::Wall) continue;
                points.push_back({Vec3(.1 * i, 4 + offset, .1 * j)});
                points.push_back({Vec3(.1 * i, .1 * j, -2 - offset)});
            }
        for (Time i = 0; i < static_cast<Time>(points.size()); ++i)
            points[i].time = end - 100000000 + (i + 1) * 100000000 / static_cast<Time>(points.size());
        return points;
    }

    TEST(Tracking, RotationAcrossWeakObservation) {
        Config config;
        // 避免单墙窗口混入上一帧的三平面约束
        config.window.maximum_interval = .1;
        Odometry odom(config);
        const Time start = 5000000000;
        for (int i = 1; i <= 600; ++i) {
            const Time time = 1000000000 + i * 10000000LL;
            const double speed = time > start ? 0.5 : 0;
            odom.addImu({time, Vec3(0, 0, speed), Vec3(0, 0, config.gravity)});
            if (i % 10 == 0) {
                auto scan = room(time, i == 500 ? View::Wall : i == 550 ? View::Sparse : View::Room);
                for (auto &p : scan) {
                    if (i == 500) p.position.y() *= .4;
                    p.position = Eigen::AngleAxisd(-speed * seconds(p.time - start),
                                                   Vec3::UnitZ()) * p.position;
                }
                odom.addScan(std::move(scan));
            }
            const auto frames = odom.processAvailable();
            if (time <= start) continue;
            ASSERT_FALSE(odom.degraded()) << i << ' ' << odom.failure();
            if (i == 500 || i == 510 || i == 550 || i == 560) {
                ASSERT_FALSE(frames.empty());
                EXPECT_EQ(frames.back().lidar_updated, i == 510 || i == 560);
                if (!frames.back().lidar_updated) EXPECT_TRUE(frames.back().cloud.empty());
            }
        }
        EXPECT_NEAR(Eigen::AngleAxisd(odom.estimate().state.pose.rotation).angle(), 1., .05);
    }

    TEST(Tracking, RotationDuringOcclusion) {
        for (double timeout : {8., .65, 0.}) {
            Config config;
            config.tracking.imu_rotation_timeout_s = timeout;
            Odometry odom(config);
            odom.setOutputResolution(.1);
            Vec3 anchor = Vec3::Zero();
            for (int i = 1; i <= 700; ++i) {
                const Time time = 1000000000 + i * 10000000LL;
                const bool turning = i > 400 && i <= 600;
                odom.addImu({time, Vec3(0, 0, turning ? .5 : 0),
                             Vec3(turning ? .3 : 0, 0, config.gravity)});
                if (i % 10 == 0) {
                    const auto blind = i <= 500 ? View::Covered : View::Sparse;
                    auto scan = room(time, i > 400 && i <= 620 ? blind : View::Room);
                    if (i > 620)
                        for (auto &p : scan)
                            p.position = Eigen::AngleAxisd(-1., Vec3::UnitZ()) * p.position;
                    odom.addScan(std::move(scan));
                }
                const auto frames = odom.processAvailable();
                if (i == 400) {
                    ASSERT_TRUE(odom.initialized());
                    anchor = odom.estimate().state.pose.position;
                }
                if (i > 400 && i <= 640)
                    for (const auto &frame : frames) {
                        EXPECT_FALSE(frame.lidar_updated);
                        EXPECT_TRUE(frame.cloud.empty());
                    }
                if (i == 620) {
                    ASSERT_TRUE(odom.degraded());
                    const auto &pose = odom.estimate().state.pose;
                    EXPECT_LT((pose.position - anchor).norm(), 1e-6);
                    EXPECT_NEAR(Eigen::AngleAxisd(pose.rotation).angle(), std::min(1., timeout * .5), .02);
                    if (timeout < 2.) break;
                }
            }
            if (timeout > 2.) {
                EXPECT_FALSE(odom.degraded()) << odom.failure();
                EXPECT_NEAR(Eigen::AngleAxisd(odom.estimate().state.pose.rotation).angle(), 1., .02);
                EXPECT_LT((odom.estimate().state.pose.position - anchor).norm(), .02);
            }
        }
    }

    TEST(Tracking, BoundedMotionDuringOcclusion) {
        for (bool resume : {false, true}) {
            Config config;
            config.tracking.imu_translation_timeout_s = .8;
            Odometry odom(config);
            odom.setOutputResolution(.1);
            // 前四秒静止，随后加速到每秒一米，遮挡半秒后已超过单次校正上限
            auto position = [](double t) { return t < .2 ? 2.5 * t * t : t - .1; };
            for (int i = 1; i <= 540; ++i) {
                const Time time = 1000000000 + i * 10000000LL;
                odom.addImu({time, Vec3::Zero(), Vec3(i > 400 && i <= 420 ? 5. : 0., 0, config.gravity)});
                if (i % 10 == 0) {
                    const bool hidden = i > 400 && (!resume || i <= 450);
                    auto scan = room(time, hidden ? View::Covered : View::Room);
                    if (!hidden && i > 400)
                        for (auto &p : scan)
                            p.position.x() -= position(seconds(p.time - 5000000000LL));
                    odom.addScan(std::move(scan));
                }
                const auto frames = odom.processAvailable();
                if (i == 400) ASSERT_TRUE(odom.initialized());
                if (i == 450) ASSERT_TRUE(odom.degraded());
                if (i > 400 && (!resume || i <= 470))
                    for (const auto &f : frames) {
                        EXPECT_FALSE(f.lidar_updated);
                        EXPECT_TRUE(f.cloud.empty());
                    }
            }
            EXPECT_EQ(odom.degraded(), !resume) << odom.failure();
            EXPECT_NEAR(odom.estimate().state.pose.position.x(), position(resume ? 1.4 : .8), .04);
            EXPECT_NEAR(odom.estimate().state.velocity.x(), resume ? 1. : 0., .05);
        }
    }

    TEST(Tracking, RejectAlternatingRecoveryOffsets) {
        Config config;
        config.window.maximum_interval = .1;
        config.tracking.imu_translation_timeout_s = .8;
        Odometry odom(config);
        odom.setOutputResolution(.1);
        for (int i = 1; i <= 520; ++i) {
            const Time time = 1000000000 + i * 10000000LL;
            odom.addImu({time, Vec3::Zero(), Vec3(0, 0, config.gravity)});
            if (i % 10 == 0) {
                auto scan = room(time, i > 400 && i <= 420 ? View::Sparse : View::Room);
                if (i > 420 && i <= 460)
                    for (auto &p : scan) p.position.x() += i % 20 ? .08 : -.08;
                odom.addScan(std::move(scan));
            }
            const auto frames = odom.processAvailable();
            if (i == 420) ASSERT_TRUE(odom.degraded());
            if (i > 420 && i <= 460)
                for (const auto &f : frames) {
                    EXPECT_FALSE(f.lidar_updated);
                    EXPECT_TRUE(f.cloud.empty());
                }
        }
        EXPECT_FALSE(odom.degraded());
        EXPECT_LT(odom.estimate().state.pose.position.norm(), .01);
    }

    TEST(Tracking, FreezeAndConfirmAgainstOriginalMap) {
        Config config;
        Odometry odom(config);
        odom.setOutputResolution(0.1);
        Time time = 1000000000;
        auto feed = [&](View view, int scans, double acceleration = 0.) {
            int accepted = 0;
            for (int i = 0; i < scans * 10; ++i) {
                time += 10000000;
                odom.addImu({time, Vec3::Zero(), Vec3(acceleration, 0, config.gravity)});
                if (i % 10 == 9) odom.addScan(room(time, view));
                for (const auto &frame : odom.processAvailable()) {
                    if (frame.lidar_updated) ++accepted;
                    else EXPECT_TRUE(frame.cloud.empty());
                }
            }
            return accepted;
        };
        ASSERT_GT(feed(View::Room, 40), 5) << odom.initializationStatus().reason;
        const auto anchor = odom.estimate().state.pose.position;
        EXPECT_EQ(feed(View::Sparse, 5), 0);
        ASSERT_TRUE(odom.degraded());
        ASSERT_GT(feed(View::Room, 8), 0);
        const auto recovered = odom.estimate().state.pose.position;
        EXPECT_EQ(feed(View::Wall, 8), 0);
        ASSERT_TRUE(odom.degraded());
        EXPECT_EQ(feed(View::Covered, 40, .3), 0);
        EXPECT_EQ(feed(View::Other, 6), 0);
        EXPECT_EQ(feed(View::Room, 1), 0);
        EXPECT_EQ(feed(View::Wall, 2), 0);
        EXPECT_EQ(feed(View::Room, 2), 0);
        EXPECT_TRUE(odom.degraded());
        EXPECT_LT((odom.estimate().state.pose.position - recovered).norm(), 1e-6);
        EXPECT_GT(feed(View::Room, 6), 0);
        EXPECT_FALSE(odom.degraded());
        EXPECT_LT((odom.estimate().state.pose.position - anchor).norm(), .01);
        EXPECT_EQ(feed(View::Covered, 10), 0);
        EXPECT_TRUE(odom.degraded());
        EXPECT_GT(feed(View::Room, 8), 0);
    }
} // namespace
