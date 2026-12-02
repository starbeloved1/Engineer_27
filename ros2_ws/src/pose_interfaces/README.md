# pose_interfaces

外部公共消息包，位于 `ros2_ws/src/pose_interfaces/`，与 `pose_solver/` 分组并列。只生成 ROS 消息，不运行节点，也不依赖检测或 PnP 实现。

| 消息 | 含义 |
| --- | --- |
| `Keypoint2D` | 原图像素 x、y、置信度 |
| `PoseDetection` | pillar／exchange 类别、分数、xyxy 框及固定 12 点 |
| `PoseDetectionArray` | 图像采集 header、尺寸、推理有效性、处理耗时及本帧检测 |
| `CorePose` | 本帧候选序号、核心原点位姿、有效性、点位图与 PnP 质量 |
| `CorePoseArray` | 采集 header、整体有效性、说明及候选核心列表 |

`PoseDetectionArray.valid=true` 表示推理正常，检测列表可以为空。`CorePoseArray.valid=true` 表示至少一个核心有效，消费者还须逐项检查 `CorePose.valid` 和时间戳。

核心位置单位为 m，姿态为单位四元数 xyzw。候选序号仅在本帧中关联相机系结果与转换结果，不是持久身份。无效候选中的 pose 不可使用，必须以 valid 和时间戳判断可用性。

点序见 `PoseDetection.msg`；可见性 mask 直接使用 12 点索引，bit4（ring）不参与当前 PnP。该位图不等同于北理压缩的 11 点串口协议。
