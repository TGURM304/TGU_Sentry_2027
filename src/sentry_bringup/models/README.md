# 神经网络模型

当前 YOLOv5 和 YOLO11 的 XML/BIN 模型来自 TongjiSuperPower 的 `sp_vision_25`。 上游 MIT 许可保存在
`LICENSE.sp_vision_25`。

在 `sentry_bringup/config/detector.yaml` 中设置 `model_config` 选择模型配置。 现有配置为 `detector_models/yolov5.yaml` 和
`detector_models/yolo11.yaml`。
`model_config` 相对此检测器配置文件，模型路径相对所选模型配置文件，也支持绝对路径。 更换 XML 时须同时更换其配套 BIN。

检测代码按输入输出布局工作，代码中不判断模型名称。 当前支持静态、单输入、单输出的单阶段四关键点模型，模型输入为浮点 NCHW
`[1,3,H,W]`。 输入尺寸从模型读取，颜色顺序、数值缩放、补边像素值与补边位置由模型配置决定。

`output.layout` 支持 `candidates_first` `[1,N,F]` 和 `channels_first` `[1,F,N]`。
`keypoint_offset` 指定连续四组 XY 的起始字段，`keypoint_order` 将模型四点重排为左上、右上、右下、左下。
坐标单位须为模型输入像素，返回时还原补边和实际缩放，保留模型关键点的物理含义。
`class_offset` 指定连续类别分数的起始字段，类别数量由 `classes` 列表决定。
`color_offset` 为非负数时读取独立颜色分数，否则使用类别条目中的 `color`。
`score_offset` 为非负数时读取目标分数，否则使用最大类别分数。
`score_sigmoid` 指定是否对该分数执行 sigmoid。 所有字段偏移均从零开始，类别和颜色顺序须与模型输出一致。

符合上述布局的 IR XML/BIN 或 ONNX 模型可以通过配置替换。 其他输出结构需要扩展后处理，普通目标框模型缺少此接口要求的四个关键点。
只接入一次推理即可输出编号、颜色和关键点的模型，当前没有二次分类或传统角点精修。 传统通道通过 `backend: traditional`
预留，当前选择时提示尚未实现。

依赖与 ROS、OpenCV 兼容的 OpenVINO Ubuntu 24 C++ 运行库，要求 C++11 ABI 为 1。 本机安装位置为
`/home/tgu/.local/share/openvino-2025.4.1`。 首次构建时指定其 CMake 路径，后续构建沿用缓存。

```bash
colcon build --cmake-args -DOpenVINO_DIR=/home/tgu/.local/share/openvino-2025.4.1/runtime/cmake
```
