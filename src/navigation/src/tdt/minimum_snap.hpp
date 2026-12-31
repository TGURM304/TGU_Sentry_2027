// 摘自 T-DT-Algorithm-2026/tdt-nav-kit b85e90d，作者 SnifferCaptain，MIT 许可见包根目录
#pragma once

#include "sfc_square.hpp"
#include <chrono>
#include <limits>

class MinimumSnap{
public:
    using MatXd = Eigen::MatrixXd;
    using VecXd = Eigen::VectorXd;
    using PointPair = SfcSquare::PointPair;
    using Map = SfcSquare::Map;

    enum class Failure{
        None = 0,                  // 没有记录到失败原因
        NoInputPath,               // 未设置路径或控制点为空
        InvalidControlPoint,       // 控制点坐标或指定速度非有限
        InvalidTimeAllocation,     // 时间分配、控制点数或阶数无效
        CorridorSizeMismatch,      // 走廊数量与控制点数量不一致
        InvalidCorridorBounds,     // 走廊边界非有限或上下界颠倒
        ConstraintRowDegenerate,   // 约束行范数为0或非有限，无法同步缩放
        SolverInitFailed,          // OsqpEigen装载数据或初始化求解器失败
        NotConverged,              // OSQP返回状态非Solved/SolvedInaccurate

        NonFiniteSolution,         // 求解结果包含非有限值
        InfeasibleSolution,        // 解回代后不满足约束边界

        InvalidSampledCurve,       // 采样分段过短或出现非有限坐标
        DimensionMismatch,         // 求解返回的系数维度与分段数不符
        CollisionRemains,          // 碰撞迭代结束仍有分段撞到障碍物
        TimeLimitReached,          // 迭代时间预算耗尽，未能完成全部修复轮
    };

    class SolveInput{
    public:
        struct Item{
            Eigen::Vector2f xy = Eigen::Vector2f::Zero();   // 控制点坐标
            Eigen::Vector2f vxvy = Eigen::Vector2f::Zero(); // 经过控制点时的物理速度，单位与xy一致，时间单位为秒
            bool useVxvy = false;                           // 是否约束速度；开启时同时固定经过xy
            PointPair corridor = {{0.f, 0.f, 0.f, 0.f}};    // 手动走廊，顺序为xmin、ymin、xmax、ymax
            bool autoCorridor = true;                       // 自动生成走廊；为false时使用corridor，不参与自动收缩
        };

        void setPath(const std::vector<Eigen::Vector2f> &path){
            items.assign(path.size(), Item{});
            for(size_t i = 0; i < path.size(); ++i){
                items[i].xy = path[i];
                if(i == path.size() - 1){
                    items[i].useVxvy = true;
                    items[i].vxvy = Eigen::Vector2f::Zero();
                }
            }
        }
        void setCollisionCheckIter(int iter){
            this->collisionIteration = iter;
        }

        void setMaxCorridorRange(float maxRange){
            this->maxCorridorRange = maxRange;
        }

        void setCorridorShrink(float shrink){
            this->corridorShrink = shrink;
        }

        void setMaxSpeed(float maxSpeed){
            this->maxSpeed = maxSpeed;
        }

        void setMaxAcc(float maxAcc){
            this->maxAcc = maxAcc;
        }

        void setNormTime(bool set){
            this->normTime = set;
        }

        [[nodiscard]] const std::vector<Item>& getItems() const { return items; }
        [[nodiscard]] int getIterNum() const { return collisionIteration; }
        [[nodiscard]] float getMaxCorridorRange() const { return maxCorridorRange; }
        [[nodiscard]] float getCorridorShrink() const { return corridorShrink; }
        [[nodiscard]] float getMaxSpeed() const { return maxSpeed; }
        [[nodiscard]] float getMaxAcc() const { return maxAcc; }
        [[nodiscard]] bool getNormTime() const { return normTime; }

        [[nodiscard]] std::vector<Eigen::Vector2f> getPath() const {
            std::vector<Eigen::Vector2f> path(items.size());
            for(size_t i = 0; i < items.size(); ++i){
                path[i] = items[i].xy;
            }
            return path;
        }

    private:
        std::vector<Item> items;
        float maxCorridorRange = std::numeric_limits<float>::max();
        float corridorShrink = 0.f;
        float maxSpeed = 5.f;
        float maxAcc = 2.f;
        int collisionIteration = 2;
        bool normTime = false;
    };

    struct SolveOutput{
        std::vector<Eigen::Vector2f> path;  // 路径点
        std::vector<PointPair> corridor;    // 迭代结果的飞行走廊
        int iter = 0;                       // 求解迭代次数
        double time = 0.;                   // 求解时间
        bool success = false;
        Failure failure = Failure::None;    // 失败原因，0表示没有记录到原因；旧调用方可忽略
    };

    MinimumSnap()=default;

    // 设置多项式阶数，稳定5阶
    void setOrder(int order);

    // 设置时间间隔
    void setDt(float dt);

    // 设置最大导数阶数
    void setMaxDx(int maxdx);

    // 设置超时限制，单位秒
    void setTL(double tl);

    // 设置严格碰撞模式
    void setStrictCollision(bool strict = true);

    // 设置碰撞地图
    void setMap(Map map, float mapping);

    SolveOutput solve(SolveInput &input);

    // 检测碰撞
    [[nodiscard]] bool lineInObsticle(const Eigen::Vector2f &start, const Eigen::Vector2f &end) const;

    [[nodiscard]] static std::vector<double> trapezoidalTimeAllocation(const std::vector<Eigen::Vector2f>& path, float maxSpeed, float maxAcc);
private:
    std::chrono::steady_clock::time_point begin;
    int order = 6;      // 阶数
    int _maxdx  = 3;    // 最大导数阶数
    float dt = 0.1;     // 时间间隔（秒）
    SfcSquare sfc;      // 安全飞行走廊生成器
    double timeLimit = 1.;      // 迭代求解的时间限制，单位秒
    bool strictCollision = false; // 是否严格碰撞检测

    [[nodiscard]] static inline int Axx(int from, int n);

    // 生成Q矩阵
    [[nodiscard]] MatXd generateQ(const std::vector<double>& timeAllocated, bool normT) const;

    // 生成A矩阵，传入的是飞行走廊的交集区域作为约束
    [[nodiscard]] MatXd generateA(const std::vector<double>& timeAllocated, bool normT) const;

    // 生成low向量
    [[nodiscard]] VecXd generateLow(const std::vector<Eigen::Vector2f>& restrictArea, float initVelocityLow = -std::numeric_limits<float>::infinity()) const;

    // 生成up向量
    [[nodiscard]] VecXd generateUp(const std::vector<Eigen::Vector2f>& restrictArea, float initVelocityUp = std::numeric_limits<float>::infinity()) const;

    // 后处理安全飞行走廊，仅切换顺序
    static std::pair<std::vector<Eigen::Vector2f>, std::vector<Eigen::Vector2f>> postProcess(const std::vector<PointPair> &corridor);

    // 带入方程求解线段
    [[nodiscard]] std::vector<Eigen::Vector2f> lineDecoder(const std::vector<double>& timeAllocated, int index, const MatXd& solutionx, const MatXd& solutiony, bool normT);

    // OSQP求解一次：items保存控制点和速度，corridor为本轮的位置约束
    // 返回每段的x、y多项式系数，按幂次从高到低排列；失败返回空矩阵
    std::pair<MatXd, MatXd> osqpExecute(
        const std::vector<double>& timeAllocated,
        const std::vector<SolveInput::Item>& items,
        const std::vector<std::array<float, 4>>& corridor,
        bool normT
    ) const;

    // OSQP迭代后端：发生碰撞时插入Item或收缩自动走廊，保留已有Item的约束
    SolveOutput _solve(
        const std::vector<double>& timeAllocated,
        const std::vector<SolveInput::Item>& items,
        float maxCorridorRange,
        float corridorShrink,
        int maxIter,
        bool normT
    );
};
