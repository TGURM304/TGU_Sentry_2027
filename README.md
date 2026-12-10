# TGU_Sentry_2027

天津工业大学 304 战队 RoboMaster 2027 赛季哨兵机器人上位机 ROS 2 工作区，面向下位机通信、自瞄、建图、导航与决策开发，使用 Ubuntu 24.04、ROS 2 Jazzy 和 C++20。

目前包含 USB CDC 遥测接收与 IMU 发布、海康相机及装甲板检测、圆点板相机标定、局部 IMU 状态缓存与健康诊断

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup robot_state.launch.py
```

`robot_state.launch.py` 统一启动状态管理、通信与可视化，`robot_state.yaml` 中的 `publish_tf` 控制 `robot_state_publisher` 是否启动，单独调试时可设置 `start_host_comm:=false`，已有 Bridge 占用端口时可设置 `start_foxglove:=false`

`host_comm` 将现有 `0x102` 云台状态报文的有效关节角转换为 `/host_comm/joint_states`，消息类型为 `sensor_msgs/msg/JointState`，对应 `chassis_joint`、`small_yaw_joint` 和 `pitch_joint`，单位为 rad，大 Yaw 反馈尚未确认时 `host_comm.yaml` 默认设置 `big_yaw_feedback_available: false`，仅发布小 Yaw 和 Pitch，确认获得真实反馈后改为 `true`

`robot_state` 独立校验并缓存 IMU 与关节反馈，发布 `/robot_state/imu`、`/joint_states` 和 `/robot_state/status`，逐关节报告反馈是否可用，缺失关节不填零，其余机械 TF 分支可根据已有反馈更新，关节超时阈值由 `joint_timeout_ms` 设置，当前时间戳来源为 HOST 接收时间

下位机关节反馈需按精简后的 `host_packets.hpp` 定义发送 16 字节 `GimbalState` 载荷，依次为 uint32 timestamp 和三个 float 相对关节角，实际固件需同步更新，关节零点和符号需与 URDF 核对

姿态继续使用独立的 `0x101` IMU 报文，四元数按 w、x、y、z 排列，IMU 与关节反馈分别维护采样时间，不合并成同步快照

`publish_tf: true` 时由同一 launch 中的 `robot_state_publisher` 根据 URDF 和实际 `/joint_states` 发布机械 TF，关节反馈缺失时诊断会标明对应关节，IMU 接收独立运行

IMU 安装轴旋转配置位于 `sentry_bringup/config/robot_state.yaml`，`imu_frame_id` 为输入坐标系，`imu_target_frame_id` 为输出坐标系

`imu_rotation_matrix` 为按行排列的 3×3 旋转矩阵 R，方向为 `v_target = R * v_input`，四元数按 `R_reference_target = R_reference_input * transpose(R)` 转换，角速度、加速度和协方差同步旋转，时间戳沿用输入

例如目标 X 对应输入负 Y、目标 Y 对应输入 X、Z 方向相同，矩阵填写 `[0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]`，并设置实际目标坐标系名称

默认使用单位矩阵保留原始轴方向，实际安装旋转需按硬件确认，修改参数后重新启动节点

整车 URDF 草稿位于 `sentry_bringup/urdf/sentry.urdf`，以大 Yaw 的 `base_link` 为根，包含整体底盘、小 Yaw、Pitch、相机、IMU 和雷达，底盘仅保留整体旋转

尺寸、关节零位、轴方向、Pitch 限位和传感器安装位置均为待修正的草稿值，IMU 暂挂在 Pitch 上，雷达暂挂在大 Yaw 上，模型只提供运动学和外形

将 `robot_state.yaml` 的 `publish_tf` 设为 `true` 后，可使用以下命令预览草稿关节角

```bash
ros2 launch sentry_bringup robot_state.launch.py preview_joint_states:=true
```

模型话题为 `/robot_description`，固定参考系选择 `base_link`，`imu_link` 与 IMU 消息的 frame_id 一致

开启 TF 后默认订阅 `/joint_states`，固定关节发布到 `/tf_static`，活动关节收到对应关节角后发布到 `/tf`

设置 `preview_joint_states:=true` 时，通过独立的 `/robot_model_preview/joint_states` 发布配置中的草稿角度，模型改为订阅该预览话题

`publish_tf: false` 时关闭本入口的模型 TF 和草稿关节角发布，状态订阅、缓存和诊断继续运行

预览关节角在 `sentry_bringup/config/robot_model_joint_states.yaml` 中修改，模型发布参数在 `robot_model.yaml` 中修改

修改源文件后重新构建 `sentry_bringup` 并重启，整车安装参数、编码器方向及 TF 发布职责仍需按实际硬件确认

自瞄通过 ros2 launch sentry_bringup auto_aim.launch.py 启动，检测、跟踪和诊断分别发布到 /auto_aim/armors、/auto_aim/tracked、/auto_aim/status

Foxglove 的图像面板订阅 /auto_aim/debug/image/compressed 可查看相机画面、检测与位姿标注，以及采集、处理和设备诊断，参数在 sentry_bringup/config/auto_aim.yaml 中设置，无订阅者时不绘制调试图像

兼容可视化用的 /auto_aim/poses 默认关闭，需要时设置 publish_pose_array: true

位姿解算以四个灯条角点、相机内参和装甲板尺寸求出相机系六自由度位姿，平面 PnP 双解在同一轨迹内依据重投影误差和朝向连续性选择
/auto_aim/armors 的 yaw_valid 表示外法向在相机水平面的投影可用于计算 yaw，yaw_camera_rad 单位为 rad
位置和四元数来自所选 PnP 解，重投影 RMS 对应所选解的角点拟合，装甲板坐标系 X 朝受击面外侧、Y 朝观察者右侧、Z 朝上
同一轨迹的三维朝向按采集时间限制变化率

## 运动管理

使用 `ros2 launch sentry_bringup motion_control.launch.py` 启动运动管理、状态管理、通信和 Foxglove Bridge，已有状态节点运行时可设置 `start_robot_state:=false`，已有 Bridge 运行时可设置 `start_foxglove:=false`

`/motion_control/cmd_vel` 接收 `geometry_msgs/msg/TwistStamped`，`frame_id` 为 `base_link`，X 向前、Y 向左，`linear.x/y` 为 m/s，`angular.z` 为 rad/s，其余分量为零

`/motion_control/gimbal_delta` 接收 `interfaces/msg/GimbalAngleRequest`，`header.stamp` 是观察和计算相对角的参考时刻，`frame_id` 为该时刻大 Yaw 的 `base_link`，yaw 绕正 Z 轴向左为正，pitch 绕负 Y 轴向上为正，单位 rad，两个角表示从参考时刻瞄准方向起算的一次性角位移，底盘持续旋转时不能解释为大 Yaw 相对底盘的机械关节角

`/motion_control/joint_targets` 保留 `trajectory_msgs/msg/JointTrajectory` 机械关节调试接口，`frame_id` 为 `base_link`，只接受一个 `time_from_start=0` 且仅含位置的点，关节名可选 `chassis_joint`、`small_yaw_joint`、`pitch_joint`，位置单位为 rad，`chassis_joint` 仅表示大 Yaw 相对底盘的关节角，不代表空间航向

底盘与云台请求独立缓存，两个云台入口共用最新请求通道，按原始时间戳接受最新有效值并拒绝乱序，依据 `request_timeout_ms` 判定有效期，相对角重复调度时保持原参考时刻和原角度，不重复累加，通信断开、会话变化或超时清除旧请求，处理频率由 `processing_hz` 设置

三个关节的类型与范围来自 `sentry_bringup/urdf/sentry.urdf`，仅机械关节目标按 URDF 限位校验，空间相对角不与机械限位直接比较，连续关节不施加固定角度限位，Pitch 的现有范围仍是机械草稿，需机械组确认，实时反馈来自 `/joint_states`，底盘和相对角请求不强制依赖大 Yaw 机械角反馈

`host_comm` 通过 `/host_comm/connection` 发布连接状态和会话号供运动请求清理，`/motion_control/status` 分别报告底盘、云台和输入状态，IMU、关节、通信各自维护有效性，`/motion_control/authorize` 暂保留兼容且拒绝启用

`/motion_control/request` 使用 `interfaces/msg/MotionRequest` 发布 100 Hz 管理结果，包含独立有效的底盘与云台请求、云台请求种类、原始参考时刻与坐标系、到期时间及连接会话号，`host_comm` 检查会话、时间和数值，已有机械关节调试请求按待确认协议编码，空间相对角仅记录待协议支持，不转成机械角，`/host_comm/status` 给出准备及拒绝次数

`host_packets.hpp` 中待确认的上位机发送协议如下，所有字段按小端紧凑排列，`sequence` 为每类报文独立递增的序号，`valid_for_ms` 为接收后的剩余有效时间，0 预留为清除请求，云台协议的控制语义和字段仍需最终确认

| ID | 报文 | 载荷 | 字段 |
| --- | --- | --- | --- |
| `0x201` | `GimbalCommand` | 19 字节 | `uint32 sequence`、`uint16 valid_for_ms`、`uint8 valid_axes`、三个 `float` 关节目标角，单位 rad |
| `0x202` | `ChassisCommand` | 18 字节 | `uint32 sequence`、`uint16 valid_for_ms`、三个 `float` 底盘速度，依次为前向 m/s、左向 m/s、绕 Z 轴 rad/s |

`valid_axes` 的 bit0、bit1、bit2 依次对应 `chassis_joint`、`small_yaw_joint`、`pitch_joint`，未置位的角度字段不参与执行，底盘速度使用 `base_link` 坐标系

实际 USB 运动发送保持编译期关闭，当前不定义空间相对角的下位机报文，待下位机确认报文字段、控制语义、RC/HOST 权限、通信超时后的独立停车和硬件急停后再开放，临时授权服务届时可移除
