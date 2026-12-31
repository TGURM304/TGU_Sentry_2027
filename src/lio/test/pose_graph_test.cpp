#include <gtest/gtest.h>
#include <fstream>
#include <numbers>
#include "backend/keyframe_map.hpp"
#include "backend/pose_graph.hpp"

TEST(KeyframeMap, StationaryHistoryAndSceneChanges) {
    backend::KeyframeMap map(.05, 2, 4, 8., zlio::Vec3::Zero(), 6);
    backend::KeyframeMap::ObservationGate gate(map, 24);
    zlio::Pose pose;
    zlio::Time stamp = 0;
    auto feed = [&](float x, bool key = false) {
        backend::Keyframe frame{++stamp, pose, pose, {{x, 0, 0}, {x, 0, 0}}};
        if (!gate.accept(frame, key)) return false;
        if (key) map.add(frame);
        else map.observe(frame);
        return true;
    };
    ASSERT_TRUE(feed(3, true));
    for (int i = 1; i < 1000; ++i) EXPECT_EQ(feed(3), i < 24);
    EXPECT_EQ(map.frameCount(), 24u);
    ASSERT_EQ(map.snapshot().points.size(), 1u);
    for (int i = 0; i < 36; ++i) feed(1);
    ASSERT_EQ(map.snapshot().points.size(), 2u);
    for (int i = 0; i < 36; ++i) feed(3);
    ASSERT_EQ(map.snapshot().points.size(), 1u);
    EXPECT_DOUBLE_EQ(map.snapshot().points.front().x(), 3.);
    EXPECT_FALSE(feed(3));
    pose.position.x() = .01;
    EXPECT_FALSE(feed(3));
    pose.position.x() = .03;
    EXPECT_TRUE(feed(3));
    for (int i = 0; i < 30; ++i) feed(3);
    EXPECT_FALSE(feed(3));
    pose.rotation = Eigen::AngleAxisd(.01, zlio::Vec3::UnitZ());
    EXPECT_TRUE(feed(3));
    EXPECT_TRUE(feed(3, true));
    EXPECT_EQ(map.size(), 2u);
}

TEST(KeyframeMap, ObservationGateLimitsAndExpiry) {
    backend::KeyframeMap map(.05, 1, 2, 8., zlio::Vec3::Zero(), 4);
    EXPECT_THROW(backend::KeyframeMap::ObservationGate(map, -1), std::invalid_argument);
    backend::KeyframeMap::ObservationGate disabled(map, 0), gate(map, 1);
    for (int i = 0; i < 20; ++i) {
        backend::Keyframe frame{i + 1, {}, {}, {{1, 0, 0}}};
        EXPECT_TRUE(disabled.accept(frame, !i));
        EXPECT_EQ(gate.accept(frame, !i), i < 4);
    }
    map.add({1, {}, {}, {{1, 0, 0}}});
    EXPECT_EQ(map.centroids().size(), 1u);
    EXPECT_TRUE(map.centroids(false, zlio::nanoseconds(2.)).empty());
}

TEST(KeyframeMap, OccludedTrailExpiresAndOnlyStablePointsAreSaved) {
    backend::KeyframeMap map(.1, 2, 2, 8., zlio::Vec3::Zero(), 3, 1.5);
    const Eigen::Vector3f wall(0, 4.05f, 0), far(3.05f, 0, 0), near(1.05f, 0, 0);
    map.add({zlio::nanoseconds(1.), {}, {}, {wall, far, far}});
    map.observe({zlio::nanoseconds(1.1), {}, {}, {wall, far}});
    EXPECT_EQ(map.centroids().size(), 2u);
    EXPECT_TRUE(map.snapshot().points.empty());
    map.observe({zlio::nanoseconds(1.2), {}, {}, {wall, near}});
    map.observe({zlio::nanoseconds(2.5), {}, {}, {near}});
    EXPECT_EQ(map.centroids().size(), 3u);
    ASSERT_EQ(map.snapshot().points.size(), 1u);
    map.observe({zlio::nanoseconds(2.6), {}, {}, {{0, -1, 0}}});
    EXPECT_EQ(map.centroids().size(), 2u);
    map.observe({zlio::nanoseconds(2.7), {}, {}, {far}});
    EXPECT_EQ(map.centroids().size(), 2u);
    zlio::Pose corrected;
    corrected.position.x() = 5;
    map.rebuild({corrected});
    EXPECT_EQ(map.centroids().size(), 2u);
    const auto snapshot = map.snapshot();
    ASSERT_EQ(snapshot.points.size(), 1u);
    EXPECT_NEAR(snapshot.points.front().x(), 5., 1e-5);
    EXPECT_NEAR(snapshot.points.front().y(), 4.05, 1e-5);
    map.observe({zlio::nanoseconds(6.), {}, {}, {{0, 6, 0}}});
    EXPECT_EQ(map.centroids().size(), 1u);
    map.observe({zlio::nanoseconds(6.1), {}, {}, {{0, 6, 0}}});
    EXPECT_TRUE(map.snapshot().points.empty());
}

TEST(KeyframeMap, StationaryObservationsFollowKeyframes) {
    backend::KeyframeMap map(.1, 2, 2, 8.);
    const Eigen::Vector3f near(1.05f, 0, 0), far(3.05f, 0, 0);
    map.add({1, {}, {}, {near}});
    EXPECT_TRUE(map.centroids().empty());
    map.observe({2, {}, {}, {near}});
    ASSERT_EQ(map.centroids().size(), 1u);
    EXPECT_THROW(map.observe({2, {}, {}, {far}}), std::invalid_argument);
    map.observe({3, {}, {}, {far}});
    map.observe({4, {}, {}, {far}});
    ASSERT_EQ(map.size(), 1u);
    EXPECT_EQ(map.stamp(), 4);
    ASSERT_EQ(map.centroids().size(), 1u);
    EXPECT_NEAR(map.centroids().front().x(), 3.05, 1e-5);
    map.add({5, {}, {}, {near}});
    zlio::Pose moved, corrected;
    moved.position.x() = .2;
    map.observe({6, moved, {}, {{.85f, 0, 0}}});
    corrected.position.x() = 5;
    corrected.rotation = Eigen::AngleAxisd(std::numbers::pi, zlio::Vec3::UnitZ());
    map.rebuild({{}, corrected});
    const auto snapshot = map.snapshot();
    ASSERT_EQ(snapshot.trajectory.size(), 2u);
    EXPECT_EQ(map[1].stamp, 5);
    ASSERT_EQ(snapshot.points.size(), 2u);
    EXPECT_NEAR(snapshot.points[0].x() + snapshot.points[1].x(), 7., 1e-5);
}

TEST(KeyframeMap, FilterRebuildAndSave) {
    backend::KeyframeMap map(.1, 2, 3, 8., zlio::Vec3::Zero(), 3);
    const Eigen::Vector3f near(1.05f, 0, 0), far(3.05f, 0, 0);
    map.add({1, {}, {}, {near, near, {0, 2, 0}}});
    EXPECT_TRUE(map.centroids().empty());
    map.add({2, {}, {}, {far, near}});
    ASSERT_EQ(map.centroids().size(), 1u);
    map.add({3, {}, {}, {far, {4, 0, 0}, {5, 0, 0}}});
    map.add({4, {}, {}, {far, {0, 1, 0}}});
    EXPECT_EQ(map.centroids().size(), 2u);
    map.add({5, {}, {}, {far, {0, 1, 0}}});
    ASSERT_EQ(map.centroids().size(), 2u);
    for (const auto &point : map.centroids()) EXPECT_GT(std::abs(point.x() - 1.05), .1);
    zlio::Pose pose;
    pose.position.x() = -4;
    map.rebuild(std::vector<zlio::Pose>(map.size(), pose));
    EXPECT_EQ(map[0].cloud->size(), 3u);
    const auto snapshot = map.snapshot();
    ASSERT_EQ(snapshot.points.size(), 1u);
    EXPECT_EQ(snapshot.trajectory.size(), 5u);
    namespace fs = std::filesystem;
    auto temp = (fs::temp_directory_path() / "lio-filter-XXXXXX").string();
    ASSERT_NE(mkdtemp(temp.data()), nullptr);
    const auto dest = fs::path(temp) / "map";
    snapshot.save(dest);
    std::ifstream file(dest / "map.pcd", std::ios::binary);
    std::string line;
    while (std::getline(file, line) && line != "DATA binary") {}
    float xyz[3]{};
    file.read(reinterpret_cast<char *>(xyz), sizeof(xyz));
    EXPECT_NEAR(xyz[0], -.95, 1e-5);
    EXPECT_EQ(file.peek(), EOF);
    fs::remove_all(temp);
}

TEST(KeyframeMap, RespectOriginRangeAndOcclusion) {
    backend::KeyframeMap map(.1, 1, 2, 2., {0, 1, 0});
    const Eigen::Vector3f near(-1.05f, 1, 0), far(-4.05f, 1, 0);
    map.add({1, {}, {}, {near, {-3, 1, 0}}});
    map.add({2, {}, {}, {far}});
    map.add({3, {}, {}, {far, near}});
    map.add({4, {}, {}, {far}});
    EXPECT_EQ(map.centroids().size(), 3u);
    map.add({5, {}, {}, {far}});
    EXPECT_EQ(map.centroids().size(), 2u);
    map.add({6, {}, {}, {near}});
    map.add({7, {}, {}, {near}});
    EXPECT_EQ(map.centroids().size(), 3u);
}

TEST(MapSnapshot, SaveOptimizedPairWithoutOverwriting) {
    namespace fs = std::filesystem;
    auto temp = (fs::temp_directory_path() / "lio-test-XXXXXX").string();
    ASSERT_NE(mkdtemp(temp.data()), nullptr);
    const auto dest = fs::path(temp) / "map";
    backend::KeyframeMap map(0.1);
    EXPECT_THROW(map.snapshot().save(dest), std::runtime_error);
    map.add({1700000000000000007LL, {}, {}, {{1, 2, 3}}});
    zlio::Pose corrected;
    corrected.position.x() = 4;
    map.rebuild({corrected});
    auto snapshot = map.snapshot();
    map.rebuild({{}});
    snapshot.save(dest);
    EXPECT_THROW(map.snapshot().save(dest), std::runtime_error);
    std::string line;
    std::ifstream trajectory(dest / "trajectory.txt");
    std::getline(trajectory, line);
    EXPECT_EQ(line, "1700000000.000000007 4 0 0 0 0 0 1");
    std::ifstream cloud(dest / "map.pcd", std::ios::binary);
    while (std::getline(cloud, line) && line != "DATA binary") {}
    float xyz[3]{};
    cloud.read(reinterpret_cast<char *>(xyz), sizeof(xyz));
    EXPECT_EQ(cloud.gcount(), sizeof(xyz));
    EXPECT_EQ(xyz[0], 5);
    EXPECT_EQ(xyz[1], 2);
    EXPECT_EQ(xyz[2], 3);
    snapshot.trajectory.front().first = 0;
    EXPECT_THROW(snapshot.save(fs::path(temp) / "broken"), std::runtime_error);
    EXPECT_EQ(std::distance(fs::directory_iterator(temp), fs::directory_iterator()), 1);
    fs::remove_all(temp);
}

TEST(PoseGraph, CorrectHistoryAndPreserveOdometry) {
    backend::PoseGraph graph;
    backend::KeyframeMap map(0.05);
    zlio::Pose odom;
    odom.rotation = Eigen::AngleAxisd(0.8, zlio::Vec3::UnitZ());
    for (double x : {0.0, 1.0, 2.0, 1.2, 0.3}) {
        odom.position.x() = x;
        const auto estimate = graph.append(odom);
        EXPECT_NEAR((estimate.position - odom.position).norm(), 0, 1e-8);
        map.add({static_cast<int64_t>(map.size()), odom, estimate, {{0, 0, 0}}});
    }
    EXPECT_THROW(graph.closeLoop(4, {}, 0.01, 0.01), std::invalid_argument);
    EXPECT_THROW(graph.closeLoop(0, {}, 0, 0.01), std::invalid_argument);
    const auto optimized = graph.closeLoop(0, {}, 0.001, 0.005);
    ASSERT_EQ(optimized.size(), 5u);
    EXPECT_LT(optimized.front().position.norm(), 1e-5);
    EXPECT_LT(optimized.back().position.norm(), 0.01);
    const auto correction = graph.mapFromOdom();
    EXPECT_LT((correction.apply(odom.position) - optimized.back().position).norm(), 1e-7);
    EXPECT_THROW(map.rebuild({}), std::invalid_argument);
    map.rebuild(optimized);
    for (const auto &p : map.centroids()) EXPECT_GT((p - odom.position).norm(), 0.1);
    odom.position.y() = 0.5;
    EXPECT_LT((graph.append(odom).position - correction.apply(odom.position)).norm(), 0.001);
    EXPECT_DOUBLE_EQ(odom.position.x(), 0.3);
}

TEST(PoseGraph, RelativeRotationDirection) {
    backend::PoseGraph graph;
    zlio::Pose odom, relative;
    for (double yaw : {0.4, 0.7, 0.9, 1.0}) {
        odom.rotation = Eigen::AngleAxisd(yaw, zlio::Vec3::UnitZ());
        graph.append(odom);
    }
    relative.rotation = Eigen::AngleAxisd(0.5, zlio::Vec3::UnitZ());
    const auto poses = graph.closeLoop(0, relative, 0.001, 0.01);
    const auto expected = poses.front().rotation * relative.rotation;
    EXPECT_LT(poses.back().rotation.angularDistance(expected), 0.002);
    EXPECT_LT((graph.mapFromOdom().rotation * odom.rotation).angularDistance(expected), 0.002);
}
