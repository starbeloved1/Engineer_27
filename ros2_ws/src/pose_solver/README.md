# pose_solver

兑矿视觉功能分组目录，与 `vision_nodes/` 并列，本目录本身不是 ROS 包。用户于 2026-12-02 确定将检测和解算拆包，TF 内置在解算包，消息定义单独放在外部。

```text
ros2_ws/src/
├── pose_interfaces/           # 公共消息定义，不运行节点
└── pose_solver/
    ├── pose_detector/         # 图像 → YOLO 二维关键点
    └── pnp_solver/            # 关键点 + CameraInfo → PnP → 包内 TF
```

| 包 | 输入 | 输出 |
| --- | --- | --- |
| [pose_interfaces](../pose_interfaces/README.md) | 消息定义文件 | Python／C++ 可用的检测、关键点、核心位姿消息 |
| [pose_detector](pose_detector/README.md) | 相机彩色图、pose 模型 | 原图二维检测结果、关键点叠图与 JPEG |
| [pnp_solver](pnp_solver/README.md) | 检测消息、CameraInfo、核心三维点配置、已有 TF | 光学系核心观测、目标系核心观测、有效位姿数组、诊断 |

复用已有 `camera_driver`，不复制相机驱动。检测和解算通过 `pose_interfaces/PoseDetectionArray` 通信，PnP 不依赖 PyTorch 或检测实现。

`pnp_solver` 的包内 TF 默认将光学系转换为 `camera_link`，与现有取矿视觉习惯一致；可配置 `base_link`，也可留空保持光学系。转换严格按图像采集时刻查询，TF 失败时保留相机结果，转换结果无效，不混用坐标系。原始和转换结果使用 `CorePoseArray`，携带候选有效性和质量。位置 m、姿态单位四元数；候选序号仅为逐帧关联，无跨帧身份保证。

```bash
# 工程根目录；会同时构建外部消息依赖
./build.sh --packages-up-to pose_detector pnp_solver camera_driver video_recorder
./run.sh --config config/pose.json pose_python:=/绝对路径/venv/bin/python3
```

`pose_config` 可覆盖两个节点的 YAML；`pose_python` 只用于检测，PnP 使用系统 Humble 环境。各节点可以通过各自 launch 独立启动。总入口的 `pose` 模式只在 `debug:true` 下运行；`debug:false` 沿用原取矿组合。当前参考几何、Jetson 性能、相机标定和实物精度均需对应验证，不以合成测试替代。

这里只负责定位，物体到 TCP／规划末端的目标换算和装配动作由后续任务模块负责。
