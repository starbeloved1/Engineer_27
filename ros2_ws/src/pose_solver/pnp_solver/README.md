# pnp_solver

负责两类视觉特征配对、二维／三维点对应、PnP、有效性验收，以及包内 TF 查询。无需 PyTorch、Ultralytics 或模型权重，可独立用关键点消息验证。

| 输入／输出 | 话题 | 类型 |
| --- | --- | --- |
| 输入 | `/pose_solver/detections` | `pose_interfaces/PoseDetectionArray` |
| 输入 | `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` |
| 输入 | `/tf`、`/tf_static` | 已有机器人／相机 TF |
| 输出 | `/pose_solver/core_observations_camera` | `pose_interfaces/CorePoseArray`，相机光学系 |
| 输出 | `/pose_solver/core_observations` | `pose_interfaces/CorePoseArray`，目标参考系 |
| 输出 | `/pose_solver/core_poses` | `geometry_msgs/PoseArray`，只包含转换后有效位姿 |
| 输出 | `/pnp_solver/diagnostics` | `diagnostic_msgs/DiagnosticArray` |

位置单位 m，姿态为单位四元数 xyzw，表示核心自身原点；无 TCP、持矿或末端偏移。`candidate_index` 只在本帧关联两份结果，不是长期身份。配对按本帧框重叠／包含，一对一合并两类特征；排序仅供观察。

`config/core_points.yaml` 暂用北理参考几何，单位 mm，加载时转为 m；原点定义为兑换柱末端中心，TL 在 +Y/+Z 侧、TR 在 −Y/+Z 侧。几何和实物的对应关系仍需核对。低置信度、非有限数和画面外点不参与 PnP，ring 暂不使用。通常采用 SQPnP RANSAC 与内点 LM 精修；仅四个共面点时采用 IPPE 候选择优，此时无冗余点剔除错误点，且可能存在姿态歧义。

TF 转换内置在 `node.py`，不单独建包。`target_frame` 默认 `camera_link`，与取矿视觉输出习惯一致；可配置为 `base_link`，为空时保持光学系。查询严格使用图像采集时间；缺失、超时或非法变换时保留相机系的有效结果，转换结果标记无效，简化 PoseArray 发布空数组。不复制北理 IMU 和固定外参，不重复广播已有机器人 TF。

无目标、输入异常和断流会撤销结果，保留原采集时间。两份结果都发布后仍须由消费者检查时间戳。`CorePoseArray` 包含失败候选及说明，`PoseArray` 只含有效候选；它不具备身份与失败原因信息，正式任务优先使用带有效性的接口。

```bash
./build.sh --packages-up-to pnp_solver
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch pnp_solver pnp_solver.launch.py
```

节点使用系统 Humble Python，参数见 `config/pnp_solver.yaml`。不启动机械臂运动。
