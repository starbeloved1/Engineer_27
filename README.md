## 视觉目录结构

相机和录像由独立的共享分组提供，取矿与兑矿并列消费相机输入：

```text
ros2_ws/src/
├── camera_driver/        # 共享：内部 camera_driver、video_recorder 两个 ROS 包
├── vision_nodes/         # 取矿：YOLO／手动 ROI → 点云与 ICP → 矿位姿
├── pose_solver/          # 兑矿：YOLO 关键点 → PnP／包内 TF → 核心位姿
├── vision_manager/       # 两条视觉链路共用的锁框协议和比赛视觉监督器
└── engineer_msg/         # 项目统一自定义消息：视觉、任务、硬件状态
```

相机配置、录像方式及独立启动方法见 [共享分组说明](ros2_ws/src/camera_driver/README.md)。目录迁移后 ROS 包名和原有话题保持不变；集中配置读取 `ros2_ws/src/camera_driver/camera_driver/config/camera.yaml`。

## 兑矿视觉定位

`ros2_ws/src/pose_solver/` 是兑矿视觉功能分组，包含 Python `pose_detector`（YOLO 关键点）和 C++ [pnp_solver](ros2_ws/src/pose_solver/pnp_solver/README.md)（关键点滤波、配对、PnP、包内 TF）。公共消息独立放在外部 `ros2_ws/src/engineer_msg/`，不单独划分 TF 包。模型来自 `model/pose.pt`，检测运行时使用参数一致的 `model/pose_inference.pt`。PnP 按北理实现移植算法，目录遵循本项目的 `include/`、`src/`、`config/`、`launch/` 组织习惯。

```bash
./build.sh --packages-up-to pose_detector pnp_solver camera_driver video_recorder
./run.sh --config config/pose.json pose_python:=/绝对路径/venv/bin/python3
```

这是独立视觉定位入口，不启动机械臂运动。比赛入口按串口模式启停对应的视觉进程。

检测输出 `/pose_solver/detections`；PnP 通过包内 TF 输出目标参考系观测 `/pose_solver/core_observations`。默认目标系为 `camera_link`，可在配置中改为 `base_link`；`/pose_solver/object_poses` 是只保留转换后有效目标的 `PoseArray`。两份结果均保留柱端原点和图像采集时间，位置单位 m，朝向为以 +Z 表达柱轴的单位四元数，不保留绕柱轴的转角。`object_axis_xyz` 默认选择原始几何的 +X 为柱轴正向。光学系完整 PnP 位姿仅在包内使用。

## 公共消息

所有项目自定义消息集中在 [engineer_msg](ros2_ws/src/engineer_msg/)：`TaskStatus`、`HardwareStatus`、`Keypoint2D`、`PoseDetection`、`PoseDetectionArray`、`CorePose`、`CorePoseArray`、`VisionFrame` 和 `VisionStatus`，以及锁框服务 `TargetLock`。串口、MTC、RViz 面板及兑矿视觉统一依赖本包。

MTC 综合任务状态发布到 `/engineer_mtc/task_status`（`engineer_msg/msg/TaskStatus`），阶段简报发布到 `/engineer_mtc/task_stage`（`std_msgs/msg/UInt8`）；取矿、存矿、兑矿通过 `task_type` 区分。

本次扩展了 `TaskStatus` 和 `PoseDetectionArray`，请执行 `./build.sh`，同步重编、重启本机和远程消费者。

## 远程 MTC 预览

Jetson 运行 `./run.sh mode:=mtc use_rviz:=false`，Ubuntu 22.04 电脑运行 `./run_rviz.sh`。

## 启动配置

编辑 `config/1.json` 后运行 `./run.sh`。

```json
{
  "debug": true,
  "mode": "mtc",
  "use_rviz": true,
  "start_camera": true,
  "start_detector": true,
  "start_icp": true,
  "start_bridge": true
}
```

`debug: true` 时，`mode` 选择 `mtc`、`vision` 或 `pose`。`use_rviz` 控制机械臂 RViz，四个 `start_*` 开关用于视觉模式。`start_icp` 在取矿视觉的 `start_detector` 开启时生效；兑矿 `pose` 模式的 `start_detector` 同时控制检测与 PnP，`start_icp` 不使用。省略 `debug` 时默认开启。

`debug: false` 时，常驻硬件控制、MoveIt、MTC、共享相机、视觉监督器、Foxglove Bridge 和录像节点，RViz 仍由 `use_rviz` 控制。此时使用各包默认 YAML 和节点默认解释器，其余 JSON 启动字段及其命令行覆盖跳过。录像是否保存视频由相机 YAML 的 `video` 控制，硬件选择由串口 YAML 的 `use_mock_hardware` 控制，运动由 MTC 的 `execute` 或 `start` 服务触发。

录像作为旁路进程运行：录像节点或其 launch 退出时只停止录制，不触发主链路停机。相机、检测、解算及运动相关核心进程仍按原规则监测，任一核心 launch 退出时统一关闭整套系统。用户按 Ctrl+C 时也会统一关闭录像，让节点正常释放视频文件。该规则同时适用于 `vision`、`pose` 和 `debug:false` 比赛组合；关闭全部核心启动开关、仅运行录像时，启动器随录像进程自身结束。

可以添加 `hardware_config`、`controller_config`、`sim_config`、`mtc_config`、`camera_config`、`vision_config`、`foxglove_config` 和 `yolo_python` 字符串字段，指定配置文件或 Python 路径。JSON 中的相对路径以 JSON 所在目录为基准，字段设为 `null` 或省略时沿用启动默认值。各包 YAML 保存硬件选择、算法和规划参数。

兑矿使用 `pose_config` 指定可包含 `pose_detector`、`pnp_solver` 两个节点的 YAML，`pose_python` 只指定检测解释器，PnP 运行 C++ 可执行文件。`config/pose.json` 的 `parameters.pose_detector` 和 `parameters.pnp_solver` 分别覆盖两包参数，合并结果通过同一个 `pose_config` 传给两个 launch。

临时覆盖可用 `./run.sh mode:=vision`，选择另一份配置可用 `./run.sh --config config/2.json`。命令行同名字段优先。

### 集中调参

`config/1.json` 的 `parameters` 按节点保存常调参数，支持 `engineer_mtc`、`serial_driver`、`video_recorder`、`icp_registration` 和 `yolo_detector`。当前集中项如下

```json
"parameters": {
  "engineer_mtc": {
    "execution": {
      "automatic": false,
      "target_wait_timeout": 3.0,
      "mode": "auto"
    }
  },
  "serial_driver": {
    "mock_mode": 2,
    "use_mock_hardware": false,
    "serial_port": "/dev/ttyACM0"
  },
  "video_recorder": {
    "video": false
  },
  "icp_registration": {
    "use_hexagon_prior": true
  },
  "yolo_detector": {
    "use_manual_roi": false,
    "conf_thres": 0.7,
    "iou_thres": 0.45,
    "device": "gpu",
    "imgsz": 640
  }
}
```

MTC 参数现按 `robot`（模型、工具及公共运动缩放）、`scene`（矿场景资源）、`execution`（执行）、`pick`（取矿）、`place`（存矿）和 `exchange`（兑矿抓柱）分组。JSON 按相同层级覆盖，例如 `"pick": {"pregrasp_distance": 0.12}`；只覆盖指定字段，组内其他字段保留。ROS 命令行使用点号名称，例如 `-p pick.pregrasp_distance:=0.12`。IK 候选数分别为 `pick.max_ik_solutions`、`place.max_ik_solutions`，OMPL 尝试次数分别为各自的 `planning_attempts`。

速度与加速度缩放统一在 `robot.velocity_scaling`、`robot.acceleration_scaling` 设置，pick/place/exchange 共用，取值范围为 `(0, 1]`。包内默认分别为 0.2、0.7，演示配置分别为 0.5、0.5。

取矿的物体坐标统一采用矿 URDF 的 `energy_link`：原点在腰部碰撞盒中心，+Z 沿矿轴朝小头。PLY 只用于 ICP 内部配准与后处理，发布前通过 `ply_to_energy_*` 转成 `energy_link`；`/vision/icp/object_poses`、`/vision/icp/raw_object_poses`（约束前结果）和 `object_*` TF 均采用此物体定义。消息 `header.frame_id` 指定其位姿相对哪个参考系表达，视觉默认是 `camera_link`，MTC 再转到基座系；这不会改变物体自身原点或轴向。手动取矿目标、碰撞模型、附着及存矿目标也采用 `energy_link`。当前 `pick.object_to_tcp_xyz/rpy` 全零，TCP 与 `energy_link` 重合、同向；沿 TCP +X 接近，按 `pick.extraction_axis: [0.0, 0.0, -1.0]` 沿矿 -Z 拔出。`robot.tip_to_tcp_*` 仍描述规划末端到实际 TCP 的机械关系，`place.storage_insertion_axis` 仍按基座系表达。

机器人、场景资源和目标订阅／采样配置在启动时固定；动作参数由对应 planner 每次规划时读取，已生成的计划保留当时的参数。

`debug: true` 时，启动脚本先读取包内 YAML，再合并显式配置文件，最后应用 `parameters`。合并结果保存在 `.cache/startup/`，并通过现有 launch 参数传给节点。设置为 `null` 或移除某个参数即可沿用基础配置。字段名称和类型按基础 YAML 校验，距离单位沿用原参数定义。

`mock_mode` 仅在模拟硬件下生效，1 为手动，2 为自动取矿，3 为兑矿抓柱。`execution.mode` 可选 `auto` 或 `step`。

修改后重新运行 `./run.sh` 生效。`debug: false` 时使用包内比赛配置，跳过 `parameters` 覆盖。

## 单目标任务与视觉切换

比赛入口 `./run.sh debug:=false` 使用包内 YAML。视觉监督器订阅 `/serial_driver/status`，mode 2 加载 YOLO、模型点云与 ICP，mode 3 加载关键点检测与 PnP，mode 1 或反馈失效时关闭业务视觉。切换时先等旧进程退出，保留共享相机、录像和控制节点。切换本身不会触发运动。独立调试的 `vision`、`pose` 模式仍直接启动指定视觉。

`/vision_supervisor/status` 报告 STOPPED、STARTING、READY 或 FAILED。就绪需要模型及处理链路已经处理新鲜输入，可以暂时没有目标。切换期间和模型尚未就绪时拒绝任务，就绪后重新发指令。模拟与真实硬件共用模式反馈，自动任务还要求发送使能 `tx_enabled` 和有效控制权。

| 启动时的 execution.automatic | 入口与流程 |
| --- | --- |
| false（默认） | 调用 `plan` 等待规划完成，再调用 `execute`。仅 `execution.mode=step` 时逐阶段调用 `next_stage` |
| true | 调用一次 `start`，自动锁框、取样、规划并连续执行，忽略 `execution.mode` |

以上服务位于 `/engineer_mtc`，类型为 `std_srvs/srv/Trigger`。两种入口互斥。mode 2 取单矿到拔离并保持附着，mode 3 兑矿到前进夹紧。只有手动流程 mode 2 可调用 `plan_manual` 或 `plan_place`，两个测试入口都跳过视觉准备。自动流程不存矿。

```bash
# 在配置好的 ROS 环境中先订阅进度与终态
ros2 topic echo /engineer_mtc/task_status
# 自动模式，另一个终端执行
ros2 service call /engineer_mtc/start std_srvs/srv/Trigger '{}'
# 两种模式都可取消
ros2 service call /engineer_mtc/cancel std_srvs/srv/Trigger '{}'
```

`start` 返回受理结果与 task_id。用该 ID 跟踪 WAITING_TARGET、SAMPLING、PLANNING、EXECUTING 和最终的 SUCCEEDED、FAILED、CANCELED，详情见 message。单次任务失败后不重试。控制模式或代次改变会取消任务。取消请求的返回仅表示已接收，停止结果以任务状态为准。取消不会自动松爪、回位或清除已附着的矿。

空闲时两个检测器各自在所属模式持续实时推理。触发后 MTC 调用当前检测器的 `~/lock_target`，等待新图像产生锁定区域。取矿固定检测框并使用新点云，兑矿固定搜索区域并逐帧更新关键点及 PnP。原有 `PoseArray` 继续发布。MTC 使用在对应 `pose_topic` 后追加 `/session` 的 `VisionFrame`，只采纳本次锁框 token 下的连续有效位姿。默认 5 帧，逐帧按采集时间转换到基座后平均。锁框、滤波预热与采样共享 `execution.target_wait_timeout`（默认 3 秒），规划另计。READY 和分步等待时保留锁框，终态通过 `~/unlock_target` 恢复实时检测。取矿使用 `model/best.pt`，保留原有布局后处理和索引选择。

## RViz 任务控制

构建 `sim_controller` 后，本机和远程 MTC RViz 都会加载 **MTC 控制**面板，提供统一规划、启动、手动目标规划、持矿存车规划、执行、下一阶段、取消和重播规划按钮。面板调用现有 MTC 服务，并显示 `/engineer_mtc/task_status` 的模式、视觉就绪状态、采样进度、任务类型、阶段和结果。

本机和远程使用同一份 `sim_controller/config/mtc.rviz`，默认显示当前任务的完整轨迹动画、规划场景、当前机器人、取矿与存车 TCP 标记，以及当前矿和槽内矿显示。

“重播规划（仅预览）”调用 `/engineer_mtc/replay`，从头播放最近成功规划的完整动画，不驱动机械臂。取矿和存车均按各自阶段 1–3 连续预览，通过状态中的 `task_type` 区分。存车可以独立请求，由后端检查当前矿的场景附着状态。新规划会作废旧预览缓存。已有任务时新请求不排队，重新规划前先完成或取消当前任务。面板等待服务超过 120 秒会清除本地等待，但不会擅自取消后台任务；后台规划期间仍可点击取消任务。

需要逐阶段调试时，将 JSON 中的 `parameters.engineer_mtc.execution.mode` 设为 `step`，规划后点击执行，收到等待下一阶段状态后点击下一阶段。`auto` 模式连续执行当前任务。手动目标规划使用节点已有的手动位姿缓存。

### 兑矿抓柱调试

兑矿视觉与 MTC 使用现有两个入口，可在不同终端分别启动：

```bash
./run.sh --config config/pose.json
./run.sh --config config/exchange.json mode:=mtc
```

`exchange.json` 默认使用模拟硬件、mode 3 和分步执行，第二个入口不重复启动相机。此处显式指定 `mode:=mtc`，以免配置文件中的 `vision` 启动另一套相机。真实机器人需单独配置实际硬件，以上模拟结果不代表实机通过。

在 mode 3 手动流程下点击“规划”，或调用 `/engineer_mtc/plan`（`std_srvs/srv/Trigger`）；再沿用 `execute`、`next_stage`、`cancel`、`replay`。一次任务保存两个 MTC Task，分别为阶段 1“开爪、到预抓取位”和阶段 2“前进、闭爪”；两段都规划成功才提交，`TaskStatus.task_type=TASK_EXCHANGE`。消息包和面板需一起重编、重启。

`engineer_mtc.yaml` 的 `exchange` 分组独立调参：默认使用 `/pose_solver/object_poses/session`，取 5 帧连续观测并按各自采集时刻转到 `base_link` 后平均。默认 `object_to_tcp_xyz: [0.0, 0.0, 0.10]`，表示从目标原点沿其自身 +Z 偏移 10 cm；`object_to_tcp_rpy` 为零。沿抓取 TCP 的 +X 接近，`pregrasp_distance` 默认 0.12 m，预抓取位沿 −X 退开同等距离；目标到 TCP 偏移、方向、规划预算及 IK 参数可单独调整，速度与加速度缩放由 `robot` 统一设置。

首版兑换柱只作为位姿目标，不新增柱体碰撞模型、不附着矿，保留现有场景与自碰撞检查。夹爪反馈继续发布，额外到位确认同 pick 暂时停用；成功表示前进夹紧动作完成，不作为已可靠夹持或装配成功的证明。mode 2 执行 pick/place，mode 3 执行 exchange；模式切换会取消活动任务、作废旧计划，不自动续跑。

## 辅助工具

`tools/` 根目录保留直接运行的入口

- `build_energy_model.py` 根据矿 STL 生成 URDF 和碰撞几何报告
- `preview_robot.sh` 一键查看完整 URDF、所有坐标系和关节角度滑块
- `preview.launch.py` 独立预览 URDF，支持关节滑块和 TF 显示
- `preview_camera.sh` 预览机械臂上的 D435 示意外壳和坐标系

`tools/rviz/` 保存模型预览用的 RViz 配置，`tools/internal/` 保存启动配置解析和 ROS 环境辅助脚本。在终端切换到工程通信域可执行 `source tools/internal/ros_env.sh`。

运行 `./tools/preview_robot.sh` 打开当前 `assets/engineer/arm.urdf`。RViz 显示完整模型及坐标系名称，X/Y/Z 轴分别为红/绿/蓝；展开左侧 TF 的 Frames 可查看各坐标系的位置、方向和父子关系。另一个 Joint State Publisher 窗口可拖动滑块调整关节角度，旋转关节数值单位为弧度，模型和坐标系会同步更新。此工具仅发布预览关节状态和 TF，使用独立本机 ROS 域。
