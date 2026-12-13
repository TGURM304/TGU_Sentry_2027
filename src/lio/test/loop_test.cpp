#include <gtest/gtest.h>
#include "backend/loop.hpp"

namespace {
    using namespace backend;
    using Cloud = std::vector<Eigen::Vector3f>;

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
        LoopClosure loops;

        bool add(double x, const Cloud &cloud, double yaw = 0) {
            zlio::Pose odom;
            odom.position.x() = x;
            odom.rotation = Eigen::AngleAxisd(yaw, zlio::Vec3::UnitZ());
            map.add({zlio::nanoseconds(1.0 + map.size()), odom, graph.append(odom), cloud});
            return loops.update(map, graph, 15);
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
        for (const auto &p : route.map.centroids())
            EXPECT_FALSE(p.x() > 2.35 && p.x() < 2.65);
        EXPECT_FALSE(route.add(0.4, points, yaw + 0.04));
        EXPECT_EQ(route.loops.count(), 1u);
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
