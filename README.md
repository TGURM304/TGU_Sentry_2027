# TGU_Sentry_2027

## 导航独立测试

Ubuntu 24.04 + ROS 2 Jazzy，先安装 OSQP v1.0.0 和 OsqpEigen v0.11.0 到同一前缀（支持 `~/.local`），保留 OSQP 的计时功能

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup lio.launch.py
```

导航使用 WorldModel 栅格、T-DT YAstar 和 MinimumSnap，参数见 `lio.yaml` 的 `navigation.ros__parameters.optimizer`，不下发底盘指令

Foxglove 选择 `map`，向 `/navigation/goal` 发布 PoseStamped，对比 `/navigation/raw_path` 和 `/navigation/path`，通过 `/navigation/corridor` 查看优化走廊
