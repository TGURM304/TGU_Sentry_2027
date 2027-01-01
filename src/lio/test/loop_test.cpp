#include <algorithm>
#include <array>
#include <gtest/gtest.h>
#include "backend/loop.hpp"

namespace {
    using namespace backend;
    using Cloud = std::vector<Eigen::Vector3f>;

    // 体素哈希表的桶数不同，不应要求遍历顺序一致
    auto sorted(const KeyframeMap &map) {
        std::vector<std::array<double, 3>> xyz;
        for (const auto &p : map.snapshot().points) xyz.push_back({p.x(), p.y(), p.z()});
        std::sort(xyz.begin(), xyz.end());
        return xyz;
    }

    // 不对称的两面墙与地面，避免对称场景的偏航歧义
    Cloud room(bool flat = false) {
        Cloud points;
        for (int i = -16; i <= 16; ++i) {
            for (int j = -10; j <= 12; ++j) {
                points.emplace_back(i * 0.12f, j * 0.12f, -1.4f);
                if (flat) continue;
                points.emplace_back(2.2f, i * 0.12f, j * 0.12f);
                if (i < 6) points.emplace_back(i * 0.12f, -1.8f, j * 0.12f);
            }
        }
        return points;
    }

    struct Route {
        KeyframeMap map{0.05};
        PoseGraph graph;
        LoopClosure loops{15, 1.0};
        LoopTiming timing;

        bool add(double x, const Cloud &cloud, double yaw = 0) {
            zlio::Pose odom;
            odom.position.x() = x;
            odom.rotation = Eigen::AngleAxisd(yaw, zlio::Vec3::UnitZ());
            map.record({zlio::nanoseconds(1.0 + map.size()), odom, graph.append(odom), cloud}, true);
            return loops.update(map, graph, timing);
        }

        void leave(const Cloud &cloud) {
            for (int i = 0; i < 3; ++i) EXPECT_FALSE(add(0, cloud));
            for (int i = 0; i < 15; ++i) EXPECT_FALSE(add(3.0 + i * 0.3, {{0, 0, 0}}));
        }
    };

    TEST(LoopClosure, DetectOptimizeRebuild) {
        Route route;
        auto points = room();
        route.leave(points);
        const double yaw = 0.6283185307179586;
        for (auto &p : points)
            p = Eigen::AngleAxisf(-yaw, Eigen::Vector3f::UnitZ()) * p;
        ASSERT_TRUE(route.add(0.3, points, yaw + 0.04));
        EXPECT_EQ(route.loops.count(), 1u);
        const auto &last = route.map[route.map.size() - 1];
        EXPECT_NEAR(last.odom_pose.position.x(), 0.3, 1e-6);
        EXPECT_LT(last.map_pose.position.norm(), 0.07);
        EXPECT_LT(last.map_pose.rotation.angularDistance(
                      Eigen::Quaterniond(Eigen::AngleAxisd(yaw, zlio::Vec3::UnitZ()))), 0.02);
        for (const auto &p : route.map.rebuilt().centroids())
            EXPECT_FALSE(p.x() > 2.35 && p.x() < 2.65);
        EXPECT_FALSE(route.add(0.4, points, yaw + 0.04));
        EXPECT_EQ(route.loops.count(), 1u);
    }

    TEST(LoopClosure, PoseCorrectionWithoutVoxels) {
        Route route;
        const auto points = room();
        route.leave(points);
        ASSERT_TRUE(route.add(0.3, points));
        const auto correction = route.graph.mapFromOdom();
        EXPECT_GT(correction.position.norm(), 0.2);
        ASSERT_FALSE(route.add(0.7, points));
        const auto &last = route.map[route.map.size() - 1];
        EXPECT_NEAR(last.odom_pose.position.x(), 0.7, 1e-6);
        EXPECT_LT((last.map_pose.position - correction.apply(last.odom_pose.position)).norm(), 0.001);
        EXPECT_TRUE(route.map.centroids().empty());
    }

    TEST(LoopClosure, ReplayTailMatchesSerialMapping) {
        Route live, serial;
        const auto points = room();
        serial.leave(points);
        ASSERT_TRUE(serial.add(0.3, points));
        serial.map = serial.map.rebuilt();
        KeyframeMap history(0.05);
        PoseGraph graph;
        LoopClosure loops{15, 1.0};
        LoopTiming timing;
        for (size_t i = 0; i < serial.map.size(); ++i) {
            auto key = serial.map[i];
            key.map_pose = live.graph.append(key.odom_pose);
            live.map.add(key);
            key.map_pose = graph.append(key.odom_pose);
            history.record(key, true);
            EXPECT_EQ(loops.update(history, graph, timing), i + 1 == serial.map.size());
        }
        auto next = history.rebuilt();
        PoseGraph trial(graph);
        EXPECT_EQ(next[0].cloud, live.map[0].cloud);
        EXPECT_NEAR(live.map[18].map_pose.position.x(), 0.3, 1e-6);
        EXPECT_LT(next[18].map_pose.position.norm(), 0.07);

        // 重建期间静止补帧、移动并再次补帧，不能沿用旧地图的位姿
        for (auto *route : {&live, &serial}) {
            zlio::Pose odom = route->map[18].odom_pose;
            route->map.observe({zlio::nanoseconds(19.5), odom, {}, {{1, 0, 0}}});
            odom.position.x() += 1;
            route->map.add({zlio::nanoseconds(20.), odom, route->graph.append(odom), {{2, 0, 0}}});
            route->map.observe({zlio::nanoseconds(20.5), odom, {}, {{3, 0, 0}}});
        }
        while (next.frameCount() < live.map.frameCount()) {
            auto [frame, key] = live.map.frame(next.frameCount());
            if (key) {
                frame.map_pose = trial.append(frame.odom_pose);
                next.add(frame);
            } else {
                next.observe(frame);
            }
        }
        EXPECT_EQ(next.size(), serial.map.size());
        EXPECT_EQ(next.stamp(), serial.map.stamp());
        EXPECT_EQ(sorted(next), sorted(serial.map));
        EXPECT_TRUE(trial.mapFromOdom().position.isApprox(serial.graph.mapFromOdom().position));
        EXPECT_EQ(history.size(), 19u);
        std::stop_source cancelled;
        cancelled.request_stop();
        EXPECT_THROW(next.rebuild(std::vector<zlio::Pose>(next.size()), cancelled.get_token()),
                     std::runtime_error);
        EXPECT_EQ(sorted(next), sorted(serial.map));
    }

    TEST(LoopClosure, RejectPlaneAndWrongGeometry) {
        for (bool flat : {true, false}) {
            Route route;
            auto points = room(flat);
            route.leave(points);
            if (!flat)
                for (auto &p : points) p.z() += 1.0f;
            EXPECT_FALSE(route.add(0.3, points));
            EXPECT_EQ(route.loops.count(), 0u);
            EXPECT_LT(route.graph.mapFromOdom().position.norm(), 1e-7);
        }
    }

    TEST(LoopClosure, IgnoreNearbySequence) {
        Route route;
        const auto points = room();
        for (int i = 0; i < 20; ++i) EXPECT_FALSE(route.add(0.03 * i, points));
        EXPECT_EQ(route.loops.count(), 0u);
    }

    TEST(LoopClosure, ReopenOnlyAfterLeavingLastLoop) {
        Route route;
        const auto points = room();
        route.leave(points);
        ASSERT_TRUE(route.add(0.25, points));
        // 转头和小幅往复不能累计成离开距离，超过十帧后仍应抑制相同回环
        for (int i = 0; i < 12; ++i)
            EXPECT_FALSE(route.add(i % 2 ? 0.25 : 1.24, {{0, 0, 0}}, i * 0.5));
        EXPECT_FALSE(route.add(0.25, points));
        EXPECT_EQ(route.loops.count(), 1u);
        EXPECT_FALSE(route.add(1.25, {{0, 0, 0}}));
        EXPECT_TRUE(route.add(0.25, points));
        EXPECT_EQ(route.loops.count(), 2u);
    }

    TEST(LoopClosure, BatchUsesFinalPosesAndAllObservations) {
        Route batch;
        const auto points = room();
        batch.leave(points);
        ASSERT_TRUE(batch.add(0.3, points));
        auto serial = batch.map.rebuilt();
        backend::Keyframe observation{zlio::nanoseconds(19.5), {}, {}, {{0, 1, 0}}};
        batch.map.record(observation, false);
        serial.observe(observation);
        for (int i = 0; i < 16; ++i) {
            EXPECT_FALSE(batch.add(3. + i * .3, {{0, 0, 0}}));
            serial.add(batch.map[batch.map.size() - 1]);
        }
        ASSERT_TRUE(batch.add(.32, points));
        serial.add(batch.map[batch.map.size() - 1]);
        ASSERT_EQ(batch.loops.count(), 2u);
        EXPECT_TRUE(batch.map.centroids().empty());
        std::vector<zlio::Pose> poses;
        for (size_t i = 0; i < batch.map.size(); ++i) poses.push_back(batch.map[i].map_pose);
        serial.rebuild(poses);
        auto result = batch.map.rebuilt();
        EXPECT_EQ(result.frameCount(), serial.frameCount());
        EXPECT_EQ(result.size(), serial.size());
        EXPECT_EQ(result.stamp(), serial.stamp());
        EXPECT_EQ(sorted(result), sorted(serial));
    }

    TEST(LoopClosure, RejectContradictoryReturnThenAcceptConsistentOne) {
        Route route;
        const auto points = room();
        route.leave(points);
        ASSERT_TRUE(route.add(0.3, points));
        for (int i = 0; i < 16; ++i) EXPECT_FALSE(route.add(3.0 + i * 0.3, {{0, 0, 0}}));
        const auto before = route.graph.mapFromOdom();
        // 场景相同，但相对上一条回环多出 0.55 米偏差
        EXPECT_FALSE(route.add(0.85, points));
        EXPECT_EQ(route.loops.count(), 1u);
        EXPECT_LT((route.graph.mapFromOdom().position - before.position).norm(), 0.01);
        EXPECT_TRUE(route.add(0.32, points));
        EXPECT_EQ(route.loops.count(), 2u);
    }
} // namespace
