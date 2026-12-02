# pnp_solver

C++ ROS 2 包，接收 Python `pose_detector` 的关键点，输出科技核心自身的完整位姿。负责关键点滤波、两类特征配对、二维／三维点对应、PnP 与包内 TF；不加载 YOLO 模型。

| 输入／输出 | 话题 | 类型 |
| --- | --- | --- |
| 输入 | `/pose_solver/detections` | `engineer_msg/PoseDetectionArray` |
| 输入 | `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` |
| 输入 | `/tf`、`/tf_static` | 已有机器人／相机 TF |
| 输出 | `/pose_solver/core_observations_camera` | `engineer_msg/CorePoseArray`，相机光学系 |
| 输出 | `/pose_solver/core_observations` | `engineer_msg/CorePoseArray`，目标参考系 |
| 输出 | `/pose_solver/core_poses` | `geometry_msgs/PoseArray`，只包含转换后有效位姿 |
| 输出 | `/pnp_solver/diagnostics` | `diagnostic_msgs/DiagnosticArray` |

位置单位 m，姿态为单位四元数 xyzw，表示核心自身原点；不附加 TCP、持矿或末端偏移。消息类型与原 Python 包一致。

## 目录与职责

组织方式与项目现有 C++ 包一致，分组目录 `pose_solver/` 本身不是 ROS 包。

```text
pnp_solver/
├── CMakeLists.txt                # ament_cmake，C++17
├── package.xml
├── include/pnp_solver/
│   ├── types.hpp                 # 算法内部数据结构，无 ROS 消息依赖
│   ├── keypoint_filter.hpp
│   ├── target_pairing.hpp
│   ├── pnp_solver.hpp
│   └── pnp_solver_node.hpp
├── src/
│   ├── main.cpp                  # 节点入口
│   ├── pnp_solver_node.cpp        # ROS 输入校验、发布、时效、包内 TF
│   ├── keypoint_filter.cpp       # 逐关键点滑动均值
│   ├── target_pairing.cpp        # pillar／exchange 配对与左右排序
│   └── pnp_solver.cpp            # 几何加载、点对应、RANSAC 和 LM
├── config/                       # PnP 参数与核心几何
└── launch/                       # 沿用 pnp_solver.launch.py
```

公共 ROS 消息仍定义在外部 `engineer_msg`；TF 内置在本包，不另建包。

## 算法来源与项目适配

北理参考本身是 Python；这里按其算法翻译为 C++。

1. `filter.py`：默认三帧逐关键点均值，按类别、类内实例序号及关键点分别维护窗口，至少 4 个点就绪才继续。尚未就绪时输出无效／空位姿。没有稳定目标身份，类内排序变化时可能混合不同实例的历史点，后续多目标任务仍需解决身份关联。
2. `double_detect.py`：沿用不同检测数量下的配对分支，以框 IoU > 0.3 或原关键点横向包含条件配对；按组中心 x 返回右、左。`candidate_index=0` 为右、`1` 为左，单目标放在 0，仅代表本帧顺序。
3. `keypoint_mapping.py`：pillar 按 TL、TR、BL、BR；exchange 按 shell_L、shell_M、shell_R、light_TL、light_BL、light_TR、light_BR 构造点对。score > 0 参与，不再叠加 PnP 侧的 0.5 门限；ring 参与滤波点数统计，不参与 PnP。
4. `pnp_solver.py`：SQPnP RANSAC，默认 3000 次、3.5 px、0.99，最少 4 个内点；内点进行 LM 精修（100 次、1e-8）。所有点数都沿用该流程，不增加 IPPE 分支、内点比例／距离／最大 RMSE 拒绝条件。输出内点重投影 RMS 供观察。

`config/core_points.yaml` 暂用北理几何。内部按原算法使用 mm，发布时转 m；也接受声明 `units: m` 的配置。原点为兑换柱末端中心，TL 在 +Y/+Z 侧、TR 在 −Y/+Z 侧，几何和实物对应关系待核对。四个共面点仍可能存在姿态歧义；沿用开源算法不代表消除这种限制。

项目适配包括：从相机话题读取内参；将现有消息转为算法内部结构；拒绝非法输入；在异常、无目标、断流、内参或坐标系变化时清空滤波历史。可见位图继续按模型 12 点顺序，bit4 不使用，与北理串口的紧凑 11 位排列不同。

TF 在 `pnp_solver_node.cpp` 中处理。`target_frame` 默认 `camera_link`，可改为 `base_link` 或留空保持光学系。严格查询图像采集时间的 TF；失败时保留相机系有效结果，目标系标记无效，PoseArray 清空。不复制北理 IMU、固定相机平移、40 mm 执行偏移或串口模块。

无目标、输入异常和断流会撤销结果，保留原采集时间。`CorePoseArray` 保留失败候选及说明；PoseArray 只含转换后有效候选。消费者仍须检查时间戳，不能把旧位姿当作持续有效。

## 构建与运行

```bash
./build.sh --packages-up-to pnp_solver
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch pnp_solver pnp_solver.launch.py
```

需要系统 Humble、OpenCV（支持 SQPnP）和 yaml-cpp；参数见 `config/pnp_solver.yaml`。launch 仍由 ROS 的 Python 启动工具解析，解算进程为 C++ 可执行文件 `pnp_solver_node`。总入口 `./run.sh --config config/pose.json` 保持不变，`pose_python` 仅选择 detector 的解释器。不启动机械臂运动。
