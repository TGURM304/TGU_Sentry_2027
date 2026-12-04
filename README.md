# TGU_Sentry_2027

天津工业大学 304 战队 RoboMaster 2027 赛季哨兵机器人 ROS 2 工作区，使用 Ubuntu 24.04、ROS 2 Jazzy 和 C++20。

## 工程内容

- `host_comm` 提供按结构体和 ID 登记的串口报文接收、CRC 校验及数据缓存。ROS 2 节点发布 IMU 数据和链路诊断，支持断线重连。
- `sentry_bringup` 管理整车启动文件和 `config/` 下的运行参数。

## 构建与启动

```bash
cd ~/tgu_sentry_2027
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup host_comm.launch.py
```

串口设备、波特率和节点参数配置在 `src/sentry_bringup/config/host_comm.yaml`。

启动时同时运行 Foxglove Bridge，连接地址为 `ws://<上位机IP>:8765`。

## 数据话题

| Topic | 类型 | 内容 |
|---|---|---|
| `/host_comm/imu` | `sensor_msgs/msg/Imu` | IMU 加速度、角速度和姿态四元数 |
| `/host_comm/status` | `diagnostic_msgs/msg/DiagnosticArray` | 连接状态、收包统计和错误计数 |
