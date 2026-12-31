// 摘自 T-DT-Algorithm-2026/tdt-nav-kit b85e90d，作者 SnifferCaptain，MIT 许可见包根目录
#pragma once

#include <Eigen/Core>
#include <array>
#include <vector>

class SfcSquare {
public:
    using PointPair = std::array<float, 4>;
    using Map = Eigen::Matrix<unsigned char, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

    Map map;
    float mapping = 1.f;
    bool isUseable() const { return map.size() > 1; }
    PointPair getBound(float x, float y, float maxRange) const;
    static PointPair shrink(PointPair bound, float shrink, const Eigen::Vector2f &point);
    std::vector<PointPair> getCorridor(const std::vector<Eigen::Vector2f> &path, float range, float margin) const;
};
