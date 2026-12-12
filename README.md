# TGU_Sentry_2027

```mermaid
flowchart TB
    subgraph bringup["sentry_bringup · 启动与配置"]
        launch_sentry["sentry.launch.py<br/>整车软件诊断入口"]
        launch_cal["camera_calibration.launch.py"]
        launch_utils["launch_utils.py<br/>配置分发、资源解析、节点构造"]
        config_all["config/sentry.yaml<br/>自瞄相机与内参、节点开关<br/>通信、状态、自瞄、运动"]
        config_cal["config/camera_calibration.yaml<br/>独立标定相机、圆点板与可视化配置"]
        model_files["models/<br/>OpenVINO XML/BIN 与对应模型描述<br/>YOLOv5 / YOLO11"]
        urdf["urdf/sentry.urdf<br/>base_link 位于大 Yaw<br/>底盘和大小 Yaw、Pitch 关节"]
    end

    subgraph hardware["设备与外部输入"]
        camera_hw["USB 工业相机"]
        stm32["STM32<br/>IMU、关节遥测<br/>执行机构闭环与硬件保护"]
        operator["人工或其他上层模块<br/>提出运动请求"]
    end

    subgraph shared["interfaces · 跨包业务消息"]
        shared_msgs["ArmorPose / ArmorPoseArray<br/>TrackedTarget / TrackedTargetArray<br/>AimSolution / ConnectionState<br/>GimbalAngleRequest / MotionRequest"]
    end

    subgraph host["host_comm · 通信节点"]
        serial_rx["USB CDC 连接、轮询、断线重连<br/>协议帧校验与会话管理"]
        packet_rx["报文解析<br/>IMU 与 GimbalState"]
        host_imu["/host_comm/imu<br/>sensor_msgs/Imu"]
        host_joints["/host_comm/joint_states<br/>sensor_msgs/JointState"]
        host_connection["/host_comm/connection<br/>interfaces/ConnectionState"]
        host_status["/host_comm/status<br/>diagnostic_msgs/DiagnosticArray"]
        motion_rx["接收 /motion_control/request<br/>检查会话、时效和数据"]
        chassis_packet["构造 ChassisCommand<br/>云台请求记录为协议未支持"]
        usb_tx_off["实际 USB 运动发送禁用"]
    end

    subgraph state["robot_state · 状态与机械坐标系"]
        imu_state["校验、缓存 IMU<br/>安装轴旋转与时效管理"]
        joint_state["逐关节校验与缓存<br/>缺失关节不填零"]
        robot_imu["/robot_state/imu<br/>sensor_msgs/Imu"]
        joint_topic["/joint_states<br/>sensor_msgs/JointState"]
        state_status["/robot_state/status<br/>diagnostic_msgs/DiagnosticArray"]
        rsp["robot_state_publisher<br/>URDF 与有效关节反馈"]
        description["/robot_description"]
        preview_joints["/robot_model_preview/joint_states<br/>可选的草稿关节角"]
        tf_topics["/tf + /tf_static<br/>底盘与大小 Yaw、Pitch 机械结构"]
    end

    subgraph vision["auto_aim · 单节点内的视觉流水线"]
        camera_sdk["Camera + 项目自带海康 SDK<br/>打开、取流、断线重连"]
        capture["相机采集线程<br/>主机收帧时刻映射 ROS 时间<br/>设备计数独立、连接代次、缓冲区"]
        latest["最新帧交换<br/>处理线程只取当前帧"]
        inference["Detector 神经网络通道<br/>OpenVINO 推理与后处理"]
        pnp["PoseSolver<br/>灯条四角点 + 内参 + 装甲板尺寸<br/>平面 PnP、解选择与重投影检查"]
        armor_topic["/auto_aim/armors<br/>interfaces/ArmorPoseArray<br/>可选原始观测，默认关闭"]
        tracker["Tracker<br/>同类一对一关联、生命周期<br/>位置速度滤波、目标锁定与切换"]
        perception_output["make_perception_output<br/>同帧 TrackerResult 转换<br/>失效时发布空结果"]
        tracked_topic["/auto_aim/tracked<br/>interfaces/TrackedTargetArray<br/>相机系位置 m 与相对速度 m/s"]
        aim_solution["/auto_aim/aim<br/>观察角、参考系弹道角与飞行时间<br/>仅发布，不接运动与击发"]
        debug_render["DebugRenderer<br/>同帧装甲板与选中目标观测方位<br/>相机系 yaw 左正、pitch 上正、图像时间<br/>状态、阶段耗时与 JPEG 编码"]
        debug_topic["/auto_aim/debug/image/compressed<br/>sensor_msgs/CompressedImage"]
        aim_status["/auto_aim/status<br/>diagnostic_msgs/DiagnosticArray"]
    end

    subgraph motion["motion_control · 单节点运动请求管理"]
        chassis_input["/motion_control/cmd_vel<br/>geometry_msgs/TwistStamped<br/>base_link 底盘速度"]
        gimbal_input["/motion_control/gimbal_delta<br/>interfaces/GimbalAngleRequest<br/>独立人工请求，base_link 参考时刻空间相对角"]
        validate["校验坐标系、数值和时间戳<br/>分别缓存最新底盘与云台请求"]
        lifecycle["100 Hz 周期处理<br/>过期清理、乱序拒绝、会话变化清理"]
        motion_request["/motion_control/request<br/>interfaces/MotionRequest<br/>有效位、到期时间、会话号"]
        motion_status["/motion_control/status<br/>diagnostic_msgs/DiagnosticArray"]
    end

    subgraph calibration["tools · 独立相机标定入口"]
        cal_camera["复用 Camera 驱动直接取流"]
        circles["圆点板识别与覆盖进度"]
        capture_service["/camera_calibration/capture<br/>保存采样 PNG"]
        calibrate_service["/camera_calibration/calibrate<br/>计算内参、畸变与重投影 RMS"]
        cal_result["标定结果输出到终端"]
        cal_preview["/camera_calibration/image/compressed<br/>/camera_calibration/pnp/image/compressed"]
        cal_status["/camera_calibration/status"]
    end

    foxglove["Foxglove Bridge<br/>查看话题、图像、诊断与 TF<br/>调用标定服务"]

    launch_sentry -.-> launch_utils
    launch_cal -.-> launch_utils
    config_all -.-> launch_utils
    config_cal -.-> launch_utils
    launch_utils -. "按节点开关启动" .-> serial_rx
    launch_utils -. "按节点开关启动" .-> camera_sdk
    launch_utils -. "按节点开关启动" .-> validate
    launch_utils -. "按节点开关启动" .-> imu_state
    launch_utils -. "publish_tf 开启时启动" .-> rsp
    launch_utils -. "预览模式" .-> preview_joints
    launch_utils -. "按节点开关启动" .-> foxglove
    launch_cal -. "启动 Bridge" .-> foxglove
    launch_cal -. "独立启动" .-> cal_camera
    shared_msgs -. "定义消息类型" .-> armor_topic
    shared_msgs -. "定义消息类型" .-> tracked_topic
    shared_msgs -. "定义消息类型" .-> host_connection
    shared_msgs -. "定义消息类型" .-> gimbal_input
    shared_msgs -. "定义消息类型" .-> motion_request
    config_all -.-> inference
    config_all -.-> camera_sdk
    config_all -.-> pnp
    config_all -.-> tracker
    config_all -.-> debug_render
    config_all -.-> lifecycle
    config_all -.-> imu_state
    config_all -.-> serial_rx
    config_cal -.-> circles
    model_files -.-> inference
    urdf -.-> rsp

    stm32 -->|"USB CDC 遥测"| serial_rx
    serial_rx --> packet_rx
    serial_rx --> host_connection
    serial_rx --> host_status
    packet_rx --> host_imu
    packet_rx --> host_joints
    host_imu --> imu_state --> robot_imu
    host_joints --> joint_state --> joint_topic
    imu_state --> state_status
    joint_state --> state_status
    urdf --> description
    joint_topic --> rsp --> tf_topics
    preview_joints -. "预览模式替代真实关节反馈" .-> rsp

    camera_hw --> camera_sdk --> capture --> latest --> inference --> pnp
    pnp -. "publish_armor_observations 开启" .-> armor_topic
    pnp --> tracker --> perception_output --> tracked_topic
    tracker --> aim_solution
    robot_imu -. "可用时使用图像时刻姿态" .-> tracker
    config_all -. "相机与 IMU 安装外参" .-> tracker
    latest --> debug_render
    pnp --> debug_render
    tracker --> debug_render
    debug_render --> debug_topic
    capture --> aim_status
    inference --> aim_status
    tracker --> aim_status

    operator --> chassis_input --> validate
    operator --> gimbal_input --> validate
    host_connection --> lifecycle
    validate --> lifecycle --> motion_request --> motion_rx --> chassis_packet --> usb_tx_off
    lifecycle --> motion_status

    camera_hw -->|"独立标定运行"| cal_camera --> circles
    circles --> capture_service
    circles --> calibrate_service --> cal_result
    circles --> cal_preview
    circles --> cal_status
    cal_result -. "人工录入标定参数" .-> config_all

    debug_topic --> foxglove
    armor_topic -. "开启后可见" .-> foxglove
    tracked_topic --> foxglove
    aim_solution --> foxglove
    aim_status --> foxglove
    state_status --> foxglove
    host_status --> foxglove
    motion_status --> foxglove
    cal_preview --> foxglove
    cal_status --> foxglove
    tf_topics --> foxglove
    foxglove -. "触发采样与标定" .-> capture_service
    foxglove -. "触发标定" .-> calibrate_service
```

## 启动与配置

`sentry_bringup/config/sentry.yaml` 集中保存 `common`、`camera`、`host_comm`、
`robot_state`、`robot_state_publisher`、`robot_model_preview`、`auto_aim`、`detector`、
`motion_control` 配置
`sentry_bringup/config/camera_calibration.yaml` 独立保存标定相机、圆点板和 Foxglove 配置
`common.nodes` 控制整车入口中的节点，单模块调试时将其他节点开关设为 `false`
`auto_aim.publish_armor_observations` 默认关闭，可在需要逐帧检查装甲板位姿时开启并重启节点
`/auto_aim/poses` 已删除，外部 Foxglove 布局或订阅脚本需改用 `/auto_aim/armors` 或 `/auto_aim/tracked`
标定入口独立使用相机，不和自瞄同时启动
两个入口分别默认读取对应的 YAML，修改参数后重新启动，也可用 `config_file:=/绝对路径/自定义.yaml` 指定配置

```bash
cd /home/tgu/tgu_sentry_2027
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup sentry.launch.py
```

相机标定使用 `ros2 launch sentry_bringup camera_calibration.launch.py`
已有标定图片的离线计算可用 `ros2 launch sentry_bringup camera_calibration.launch.py start_camera:=false`
模型选择修改 `detector.model_config`，相对 `sentry_bringup` 安装目录解析
模型描述和 XML/BIN 位于 `models/`，URDF 位于 `urdf/`
`camera_calibration.image_directory` 的相对路径以工作区根目录为基准
当前硬件运动发送仍处于禁用状态
