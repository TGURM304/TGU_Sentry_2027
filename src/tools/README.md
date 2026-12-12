# tools

维护与标定工具包，目前提供圆点板相机标定，通过 Foxglove 采图和计算结果

标定节点复用自瞄的相机 SDK 驱动，独立线程直接取流并复用图像缓冲区，预览和采图使用最新帧，算法位于
`include/camera_calibration/` 与 `src/camera_calibration/`，参数统一配置在
`sentry_bringup/config/sentry.yaml` 的 `camera` 和 `camera_calibration` 段中，包含相机硬件、内参与标定板参数

```bash
cd /home/tgu/tgu_sentry_2027
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup camera_calibration.launch.py
```

启动前停止正在运行的自瞄或其他占用相机和 Foxglove Bridge 端口的程序，当前配置为白底黑点、7 列 7 行的规整圆点板，横纵圆心间距均为
20 mm

`grid_type` 选择 `symmetric` 规整网格或 `asymmetric` 交错网格，交错网格相邻行错开半个水平间距，`board_columns`、
`board_rows` 设置点数，`column_spacing_mm`、`row_spacing_mm` 设置横纵圆心间距，`circle_color` 选择 `black` 白底黑点或
`white` 黑底白点

Foxglove 的 Image 面板选择 `/camera_calibration/image/compressed`，Raw Messages 面板选择 `/camera_calibration/status`，其中
`camera_connected`、`camera_fps` 和 `data_stale` 表示相机连接、实际取流帧率和图像是否过期

首次标定可在 `sentry.yaml` 的 `camera` 段将 `calibration_width` 和 `calibration_height` 设为 `0`，将
`camera_matrix` 与 `distortion_coefficients` 设为 `[]`，也可同时省略这四项，标定节点仍可采图、计算和输出结果

实时 PnP 画面选择 `/camera_calibration/pnp/image/compressed`，无内参时显示等待标定，标定完成后自动使用本次结果，无需重启节点
已有内参时则从启动开始使用配置值，结果会在本次标定完成后更新，内参须与当前相机分辨率和镜头设置一致
`/camera_calibration/status` 中的 `pnp_calibration_available` 和 `pnp_calibration_source` 显示内参是否可用及来源
启动自瞄前须将终端输出的四项结果写回 `sentry.yaml` 的 `camera` 段

PnP 画面显示圆点板中心在相机坐标系中的 X、Y、Z、直线距离和当前帧重投影 RMS，红、绿、蓝线分别表示圆点板局部 X、Y、Z 正方向，状态话题提供
`pnp_valid` 和对应数值，未检测到完整圆点板时清除当帧位姿

规整且无方向标记的方形圆点板在旋转后可能得到不同的行列起点，坐标轴显示会随检测顺序转动，板中心位置和距离仍可用于验证

预览右侧包含覆盖仪表盘，位置九宫格按圆点板中心统计，绿色框提示下一张建议拍摄区域，青色框表示当前圆点板位置

画面占比按圆心包围矩形投影面积分为小于 8%、8% 至 20%、大于等于 20% 三档，倾斜按对边长度差近似统计左、右、上、下边更靠近镜头的情况，长度差达到较长边的
12% 时计入对应方向

每档目标由 `coverage_views_per_bin` 设置，默认两张，只有成功保存的原图计入进度，重启后从已有图片恢复，状态话题的
`next_capture_hint` 提供中文补拍建议

进度用于指导位置、距离和透视变化的采样，不作为标定质量或实际角度的判定，计算标定仍按 `minimum_views` 检查图片数量

在 Service Call 面板使用 `{}` 请求调用以下 `std_srvs/srv/Trigger` 服务

- `/camera_calibration/capture` 保存当前有效圆点板原图
- `/camera_calibration/calibrate` 启动后台标定并立即返回受理结果，`calibration_running` 表示计算是否仍在进行，完成后
  `calibration_rms` 提供总体重投影 RMS，`last_action` 和 `calibration_error` 反馈结果，详细参数输出到启动节点的终端

也可通过 SSH 调用

```bash
ros2 service call /camera_calibration/capture std_srvs/srv/Trigger '{}'
ros2 service call /camera_calibration/calibrate std_srvs/srv/Trigger '{}'
```

采图从 SDK 完整分辨率的 BGR8 帧直接保存为无损 PNG，预览缩放和 JPEG 编码只用于显示

原始图片保存到工作区 `data/camera_calibration/circles/`，启动时加载已有图片，同一批次的有效图片需要相同分辨率，配置默认至少采集
12 张

采集时保持实际使用的分辨率、焦距和对焦位置，改变标定板位置、距离和倾角，覆盖画面中心与边缘，避免模糊、反光和重复姿态

终端以 `sentry.yaml` 的 `camera` 段格式输出分辨率、内参、五个畸变系数，以及总体和每张图片的重投影 RMS，单位为像素，可将需要的参数复制到相机配置中

不启动相机也可从已有图片计算，启动后调用标定服务即可

```bash
ros2 launch sentry_bringup camera_calibration.launch.py start_camera:=false
```

移除异常图片后重启标定节点以重新加载，Ctrl+C 停止整个标定 launch
