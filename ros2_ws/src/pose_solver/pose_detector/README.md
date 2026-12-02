# pose_detector

仅负责图像到 YOLO-Pose 关键点。模型来自港科 `yolopose/v11.02`；运行时加载工程根目录 `model/pose_inference.pt` 安装到本包的副本，原始 `model/pose.pt` 保留，来源和兼容处理见根目录 `model/pose.md`。

| 输入／输出 | 话题 | 类型 |
| --- | --- | --- |
| 输入 | `/camera/camera/color/image_raw` | `sensor_msgs/Image` |
| 输出 | `/pose_solver/detections` | `pose_interfaces/PoseDetectionArray` |
| 输出 | `/pose_solver/image` | `sensor_msgs/Image` |
| 输出 | `/pose_solver/image/compressed` | `sensor_msgs/CompressedImage` |

检测结果保留采集时间、光学坐标系和原图尺寸。关键点已恢复到原始图像像素，不重复缩放。正常漏检发布 `valid=true` 的空检测列表；异常、过期、重复／倒退时间戳和断流发布 `valid=false`。断流不刷新原采集时间，下游仍需自己检查时效。

`detector.py` 负责模型和 Results 解析，`node.py` 负责 ROS、时效与叠图，`config/pose_detector.yaml` 保存参数。检测不读取 CameraInfo，不执行 PnP 或 TF。叠图展示检测框和对应类别的关键点，PnP 位姿可通过结果话题查看。

```bash
# 工程根目录
./build.sh --packages-up-to pose_detector
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch pose_detector pose_detector.launch.py pose_python:=/绝对路径/venv/bin/python3
```

已有相机即可独立运行。CPU 调试可在 launch 后添加 `device:=cpu`。推理环境安装本包 `requirements.txt`，Jetson 的 torch／torchvision 按实际 JetPack 准备，不照搬当前电脑的 CPU 环境。
