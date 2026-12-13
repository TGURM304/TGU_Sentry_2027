#include <gtest/gtest.h>
#include <fstream>
#include "backend/keyframe_map.hpp"
#include "backend/pose_graph.hpp"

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
