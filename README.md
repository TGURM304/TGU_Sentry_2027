# TGU_Sentry_2027

TGU 304 战队哨兵上位机工作区，使用 Ubuntu 24.04、ROS 2 Jazzy 和 C++20

自瞄已实现检测、PnP、多板关联、整车 IMM-UKF 跟踪与瞄准解算
整车滤波使用方位、俯仰、距离观测，按板面斜视与距离调整测量噪声，使用位置 NIS 统计判断轨迹发散
运行参数集中在 `src/sentry_bringup/config/sentry.yaml`

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup sentry.launch.py
```

```bash
colcon test --packages-select auto_aim
colcon test-result --test-result-base build/auto_aim --verbose
```

自瞄诊断中的 `vehicle_nis`、`vehicle_nis_failure_rate` 和
`vehicle_innovation_condition_number` 分别用于检查观测一致性、失败窗口和创新协方差数值状态
