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

`host_comm` 将现有 `0x102` 云台状态报文的三个关节角转换为 `/host_comm/joint_states`，消息类型为 `sensor_msgs/msg/JointState`，对应 `chassis_joint`、`small_yaw_joint` 和 `pitch_joint`，单位为 rad

`robot_state` 独立校验并缓存 IMU 与关节反馈，发布 `/robot_state/imu`、`/joint_states` 和 `/robot_state/status`，关节超时阈值由 `joint_timeout_ms` 设置，当前时间戳来源为 HOST 接收时间

下位机关节反馈需按精简后的 `host_packets.hpp` 定义发送 16 字节 `GimbalState` 载荷，依次为 uint32 timestamp 和三个 float 相对关节角，实际固件需同步更新，关节零点和符号需与 URDF 核对

姿态继续使用独立的 `0x101` IMU 报文，四元数按 w、x、y、z 排列，IMU 与关节反馈分别维护采样时间，不合并成同步快照

`publish_tf: true` 时由同一 launch 中的 `robot_state_publisher` 根据 URDF 和实际 `/joint_states` 发布机械 TF，关节报文缺失时诊断为等待数据，IMU 接收独立运行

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

使用 ros2 launch sentry_bringup motion_control.launch.py 启动 motion_control、robot_state、host_comm 和一个 Foxglove Bridge，已有状态节点运行时可使用 start_robot_state:=false，已有 Bridge 运行时可使用 start_foxglove:=false

/motion_control/cmd_vel 接收 geometry_msgs/msg/TwistStamped，坐标系为 base_link，X 向前、Y 向左，linear.x 与 linear.y 单位为 m/s，angular.z 单位为 rad/s，其余运动分量须为零，时间戳须在 request_timeout_ms 内

/motion_control/authorize 为 std_srvs/srv/SetBool，false 撤销授权，true 需要通信与机器人状态健康且底盘输出协议可用，目前固定拒绝 true，/motion_control/status 报告初始化、待机、运行或故障状态及原因

host_comm 已具备按当前协议编码并发送主机到下位机报文的底层能力，保留现有接收与遥测发布，诊断增加 tx_frames、tx_bytes、tx_failed

本地 STM32 参考协议仅定义了 0x201 云台指令，没有底盘运动报文，因此本阶段不发送底盘指令，也不接入视觉瞄准或击发，人工运动授权保持不可用

实车底盘联调前需由下位机确认运动报文 ID、字段、单位、坐标系、时间戳及有效期、使能与解除方式、通信超时后的独立停车保护、硬件急停机制，再将已确认的协议和发送路径接入
