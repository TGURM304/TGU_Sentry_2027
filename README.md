# TGU_Sentry_2027

## 数据接口

`ros2 launch sentry_bringup sentry.launch.py` 启动整车，`host_comm` 按 `sentry.yaml` 中的 `imu_rotation_matrix` 校正安装轴向，`auto_aim` 直接订阅 `/host_comm/imu`，`robot_state_publisher` 默认使用 `/joint_states` 的真实反馈

`0x102` 关节反馈当前由下位机按 200 Hz 发送，40 字节载荷依次为毫秒时间戳、三轴角度、三轴角速度和三轴力矩，每组均按大 Yaw、小 Yaw、Pitch 排列，GM6020 力矩由电流估算

`host_comm` 逐帧分发 IMU 和关节反馈，双路各 1 kHz 时共需 100000 字节/秒（含帧头和校验），使用 USB CDC 时需核实实际吞吐，普通 921600 波特率的 8N1 串口带宽不足

`lio` 校验前端里程计和后端定位，导航与地图保存订阅 `/lio/localization/pose` 和 `/lio/localization/valid`，定位状态见 `/lio/localization/status`

## 导航独立测试

Ubuntu 24.04 + ROS 2 Jazzy，先安装 OSQP v1.0.0 和 OsqpEigen v0.11.0 到同一前缀（支持 `~/.local`），保留 OSQP 的计时功能

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup lio.launch.py
```

独立启动 LIO 时默认启动下位机通信、关节 TF 与运动控制节点，已启动整车时追加 `robot_model:=false foxglove:=false`，避免重复打开串口、发布 TF、仲裁指令或启动 Bridge

导航使用 WorldModel 栅格、T-DT YAstar 和 MinimumSnap，跟踪控制器将 `/navigation/path` 转为 `base_link` 速度发布到 `/motion_control/cmd_vel`，经 `motion_control` 与 `host_comm` 下发 `0x202` 底盘指令，建图或仅验证规划时可加 `controller:=false`

Foxglove 选择 `map`，向 `/navigation/goal` 发布 PoseStamped，对比 `/navigation/raw_path` 和 `/navigation/path`，通过 `/navigation/corridor` 查看优化走廊
