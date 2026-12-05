# tools

维护与标定工具包，目前提供圆点板相机标定，通过 Foxglove 采图和计算结果

标定节点订阅 `camera_node` 的 BGR8 原始图像，算法位于 `include/camera_calibration/` 与 `src/camera_calibration/`，参数统一配置在
`sentry_bringup/config/camera_calibration.yaml` 中

```bash
cd /home/tgu/tgu_sentry_2027
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch sentry_bringup camera_calibration.launch.py
```

启动前停止其他占用相机和 Foxglove Bridge 端口的程序，交错圆点板默认示例为每行 4 点、11 行，同行圆心水平间距 20 mm、相邻行垂直间距 10 mm，需按实际标定板修改配置

`board_columns`、`board_rows` 设置点数，`column_spacing_mm`、`row_spacing_mm` 设置上述两种间距，`circle_color` 选择 `black` 白底黑点或 `white` 黑底白点，相邻行按半个水平间距错开

Foxglove 的 Image 面板选择 `/camera_calibration/image/compressed`，Raw Messages 面板选择 `/camera_calibration/status`

预览右侧包含覆盖仪表盘，位置九宫格按圆点板中心统计，绿色框提示下一张建议拍摄区域，青色框表示当前圆点板位置

画面占比按圆心包围矩形投影面积分为小于 8%、8% 至 20%、大于等于 20% 三档，倾斜按对边长度差近似统计左、右、上、下边更靠近镜头的情况，长度差达到较长边的
12% 时计入对应方向

每档目标由 `coverage_views_per_bin` 设置，默认两张，只有成功保存的原图计入进度，重启后从已有图片恢复，状态话题的
`next_capture_hint` 提供中文补拍建议

进度用于指导位置、距离和透视变化的采样，不作为标定质量或实际角度的判定，计算标定仍按 `minimum_views` 检查图片数量

在 Service Call 面板使用 `{}` 请求调用以下 `std_srvs/srv/Trigger` 服务

- `/camera_calibration/capture` 保存当前有效圆点板原图
- `/camera_calibration/calibrate` 计算标定，返回总体重投影 RMS，详细结果输出到启动节点的终端

也可通过 SSH 调用

```bash
ros2 service call /camera_calibration/capture std_srvs/srv/Trigger '{}'
ros2 service call /camera_calibration/calibrate std_srvs/srv/Trigger '{}'
```

原始图片保存到工作区 `data/camera_calibration/circles/`，启动时加载已有图片，同一批次的有效图片需要相同分辨率，配置默认至少采集 12
张

采集时保持实际使用的分辨率、焦距和对焦位置，改变标定板位置、距离和倾角，覆盖画面中心与边缘，避免模糊、反光和重复姿态

终端以 ROS 参数 YAML 格式输出分辨率、内参、五个畸变系数，以及总体和每张图片的重投影 RMS，单位为像素，可将需要的参数复制到相机配置中

不启动相机也可从已有图片计算，启动后调用标定服务即可

```bash
ros2 launch sentry_bringup camera_calibration.launch.py start_camera:=false
```

移除异常图片后重启标定节点以重新加载，Ctrl+C 停止整个标定 launch
