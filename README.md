[三矿取矿读码与现场调试](MULTI_PICK.md) · 实拍视觉、六矿编号、模拟机械臂与 RViz 分步操作。

[自动诊断记录](MULTI_PICK.md#自动诊断记录) · 默认随启动器运行，复盘从 `logs/latest/summary.json` 开始。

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

相机输入见 [camera.yaml](ros2_ws/src/camera_driver/camera_driver/config/camera.yaml)，录像与启动方式见下文。目录迁移后 ROS 包名和原有话题保持不变；集中配置读取 `ros2_ws/src/camera_driver/camera_driver/config/camera.yaml`。

## 兑矿视觉定位

`ros2_ws/src/pose_solver/` 是兑矿视觉功能分组，包含 Python `pose_detector`（YOLO 关键点）和 C++ [pnp_solver](ros2_ws/src/pose_solver/pnp_solver/README.md)（关键点滤波、配对、PnP、包内 TF）。公共消息独立放在外部 `ros2_ws/src/engineer_msg/`，不单独划分 TF 包。模型来自 `model/pose.pt`，检测运行时使用参数一致的 `model/pose_inference.pt`。PnP 按北理实现移植算法，目录遵循本项目的 `include/`、`src/`、`config/`、`launch/` 组织习惯。

```bash
./build.sh --packages-up-to pose_detector pnp_solver camera_driver video_recorder
./run.sh --config config/pose.json pose_python:=/绝对路径/venv/bin/python3
```

这是独立视觉定位入口，不启动机械臂运动。比赛入口按串口模式启停对应的视觉进程。

检测输出 `/pose_solver/detections`；PnP 通过包内 TF 输出目标参考系观测 `/pose_solver/core_observations`。默认目标系为 `camera_link`，可在配置中改为 `base_link`；`/pose_solver/object_poses` 是只保留转换后有效目标的 `PoseArray`。两份结果均保留柱端原点和图像采集时间，位置单位 m，朝向为以 +Z 表达柱轴的单位四元数，不保留绕柱轴的转角。`object_axis_xyz` 默认选择原始几何的 +X 为柱轴正向。光学系完整 PnP 位姿仅在包内使用。

## 公共消息

所有项目自定义消息集中在 [engineer_msg](ros2_ws/src/engineer_msg/)：`TaskStatus`、`PickDiagnostics`、`HardwareStatus`、`Keypoint2D`、`PoseDetection`、`PoseDetectionArray`、`CorePose`、`CorePoseArray`、`VisionFrame` 和 `VisionStatus`，以及锁框服务 `TargetLock`。串口、MTC、RViz 面板及兑矿视觉统一依赖本包。

MTC 综合任务状态发布到 `/engineer_mtc/task_status`（`engineer_msg/msg/TaskStatus`），阶段简报发布到 `/engineer_mtc/task_stage`（`std_msgs/msg/UInt8`）；取矿、存矿、兑矿通过 `task_type` 区分。

新增 `MineralLayout`、`StorageRequest`，扩展了 `TaskStatus`、`HardwareStatus` 和 `TargetLock`，请执行 `./build.sh`，同步重编、重启本机和远程消费者。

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

`debug: false` 同时启动硬件控制、MoveIt、MTC 与视觉监督器。共享相机、检测、ICP、Bridge 和 RViz 沿用启动开关。组合启动也会应用 JSON，启动前请核对有效配置中的 `use_mock_hardware`、`execution.automatic` 和 `pick.multi_target`。仓库的 [systemd 示例](tools/systemd/engineer27.service) 沿用指定 JSON 的启动模式，默认 1.json 为独立视觉。示例未安装，部署时需按车端路径、解释器和实际入口调整。

**Jetson 自启动管理**

在项目根目录用运行 ROS 的用户执行 `./tools/systemd/manage.sh <命令>`。安装时按当前用户、项目绝对路径和虚拟环境生成服务，未激活环境时沿用 `$HOME/venv`。先运行 `preview` 检查路径。运行前确保工作区已经构建，手工启动的同一流程已退出。

| 命令 | 影响 |
| --- | --- |
| `install` | 安装或更新服务并启用开机启动，当前进程不变 |
| `restart` | 立即停止旧服务并启动新进程，未运行时直接启动。重新读取 `config/1.json`，不自动构建 |
| `start` / `stop` | 启动或停止本次服务，不改变开机设置 |
| `enable` / `disable` | 仅修改开机启动设置 |
| `status` / `logs` / `follow` | 查看服务状态、最近 100 行日志或实时日志 |
| `uninstall` | 停止、禁用并删除已安装的服务文件 |

`restart` 操作整个服务，须先确认机械臂停稳、没有存矿交接。服务处于 active 只代表进程已启动。手动重启不等待异常重启的 5 秒间隔，旧进程退出和设备初始化仍需时间。修改服务模板后需重新 install，单独修改 JSON 只需 restart。

Foxglove Bridge 和录像均作为旁路运行，任一退出不触发主链路停机。相机、检测、解算及运动相关核心进程仍按原规则监测，任一核心 launch 退出时统一关闭整套系统。用户按 Ctrl+C 时也会统一关闭录像，让节点正常释放视频文件。该规则同时适用于 `vision`、`pose` 和 `debug:false` 比赛组合；关闭全部核心启动开关、仅运行录像时，启动器随录像进程自身结束。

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
    "hexagon_nominal_radius": 0.0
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

MTC 参数现按 `robot`（模型、工具及公共运动缩放）、`scene`（矿场景资源）、`execution`（执行）、`pick`（取矿）、`place`（存矿）和 `exchange`（兑矿抓柱）分组。JSON 按相同层级覆盖，例如 `"pick": {"pregrasp_distance": 0.12}`；只覆盖指定字段，组内其他字段保留。ROS 命令行使用点号名称，例如 `-p pick.pregrasp_distance:=0.12`。

取矿每颗有 `pick.planning_total_timeout=10.0` 秒搜索预算，每次 OMPL 请求最多 `planning_time=5.0` 秒、内部 `planning_attempts=10` 次尝试。每个方向最多 `max_ik_solutions=20` 次 IK 搜索，每个通过接近和拔离验证的构型最多独立连接 `paths_per_ik=2` 次。收集到 `max_pick_candidates=20` 条完整候选或耗尽预算后，选预抓取与后续任务代价之和最小的解。请把旧的 `pick.max_task_solutions` 覆盖迁移到 `pick.max_pick_candidates`。存矿和兑矿保留原 `max_task_solutions`，分别默认 8 和 20。

速度与加速度缩放统一在 `robot.velocity_scaling`、`robot.acceleration_scaling` 设置，pick/place/exchange 共用，取值范围为 `(0, 1]`。包内默认分别为 0.2、0.7，演示配置分别为 0.5、0.5。

取矿的物体坐标统一采用矿 URDF 的 `energy_link`：原点在腰部碰撞盒中心，+Z 沿矿轴朝小头。PLY 用于 ICP 配准，在布局拟合及对外发布前通过 `ply_to_energy_*` 转成 `energy_link`；`/vision/icp/object_poses`、`/vision/icp/raw_object_poses`（约束前结果）和 `object_*` TF 均采用此物体定义。消息 `header.frame_id` 指定其位姿相对哪个参考系表达，调试话题默认用 `camera_link`。取矿业务话题 `/vision/icp/object_poses/session` 和 `/vision/icp/object_poses/layout` 在视觉侧按点云采集时刻转到 `base_link`。这不会改变物体自身原点或轴向。手动取矿目标、碰撞模型、附着及存矿目标也采用 `energy_link`。当前取矿 TCP 与矿原点重合，`pick.object_to_tcp_rpy` 绕矿 X 轴旋转 180°，单矿和多矿的 TCP +Z 均对齐矿 −Z。多矿绕矿 Z 轴在车辆侧 0°、±10°、±20°、±30° 搜索；沿 TCP +X 接近，按 `pick.extraction_axis: [0.0, 0.0, -1.0]` 沿矿 -Z 拔出。`robot.tip_to_tcp_*` 仍描述规划末端到实际 TCP 的机械关系，`place.storage_insertion_axis` 仍按基座系表达。

机械臂起点容差只在 [moveit_controllers.yaml](ros2_ws/src/moveit_config/config/moveit_controllers.yaml) 的 `trajectory_execution.allowed_start_tolerance` 配置，默认 0.2 rad（约 11.46°）。MoveIt 和 MTC 在启动时共同加载。多矿存矿回位后，若任一轴偏离预规划起点超过容差，则放弃缓存并重新规划。执行前若实际关节反馈偏离所选轨迹起点超过容差，MTC 直接拒绝执行，不等待。夹爪开度和规划内部阶段衔接另行检查。

机器人、场景资源和目标订阅／采样配置在启动时固定；动作参数由对应 planner 每次规划时读取，已生成的计划保留当时的参数。

两种启动模式下，启动脚本先读取包内 YAML，再合并显式配置文件，最后应用 `parameters`。合并结果保存在 `.cache/startup/`，并通过现有 launch 参数传给节点。设置为 `null` 或移除某个参数即可沿用基础配置。字段名称和类型按基础 YAML 校验，距离单位沿用原参数定义。

`mock_mode` 仅在模拟硬件下生效，1 为手动，2 为自动取矿，3 为兑矿抓柱。`execution.mode` 可选 `auto` 或 `step`。

修改后重新运行 `./run.sh` 生效。构建可用 `./build.sh -j4` 指定单包编译并发，已安装 ccache 时自动启用。

## 单目标任务与视觉切换

比赛入口 `./run.sh debug:=false` 读取同一套配置。视觉监督器订阅 `/serial_driver/status`，mode 2 加载 YOLO、模型点云与 ICP，mode 3 加载关键点检测与 PnP，收到有效 mode 1 才按模式关闭业务视觉。反馈中断、过期或故障时保留当前视觉组，硬件控制与任务中断检查仍生效。切换时先等旧进程退出，保留共享相机、录像和控制节点。切换本身不会触发运动。独立调试的 `vision`、`pose` 模式仍直接启动指定视觉。

`/vision_supervisor/status` 报告 STOPPED、STARTING、READY 或 FAILED。取矿 mode 2 以 YOLO 检测消息采集年龄和接收间隔不超过 1 秒判断就绪（`pick.detection_topic` 默认 `/vision/yolo/detections`、`pick.detection_max_age` 默认 1.0），可暂时没有检测框，不等待 ICP 位姿；同时要求近期的 `/vision/icp/health` 就绪，检查模型、内参、点云与检测输入。锁框前不运行 ICP。兑矿 mode 3 仍按原视觉业务帧判断就绪。手动请求和直接服务请求在未就绪时返回失败。稳定 mode 2 下空闲的多矿自动串口 START 可等待 3 秒，详见[故障恢复说明](MULTI_PICK.md#任务中断和恢复)。模拟与真实硬件共用模式反馈，自动任务还要求发送使能 `tx_enabled` 和有效控制权。

| 启动时的 execution.automatic | 入口与流程 |
| --- | --- |
| false（默认） | 调用 `plan` 等待规划完成，再调用 `execute`。仅 `execution.mode=step` 时逐阶段调用 `next_stage` |
| true | 调用一次 `start`，自动锁框、取样、规划并连续执行，忽略 `execution.mode` |

以上服务位于 `/engineer_mtc`，类型为 `std_srvs/srv/Trigger`。两种入口互斥。mode 2 取单矿到拔离并保持附着，mode 3 兑矿到前进夹紧。只有手动流程 mode 2 可调用 `plan_manual` 或 `plan_place`，两个测试入口都跳过视觉准备。单矿自动流程不存矿。

```bash
# 在配置好的 ROS 环境中先订阅进度与终态
ros2 topic echo /engineer_mtc/task_status
# 自动模式，另一个终端执行
ros2 service call /engineer_mtc/start std_srvs/srv/Trigger '{}'
# 两种模式都可取消
ros2 service call /engineer_mtc/cancel std_srvs/srv/Trigger '{}'
```

`start` 返回受理结果与 task_id。用该 ID 跟踪 WAITING_TARGET、SAMPLING、PLANNING、EXECUTING 和最终的 SUCCEEDED、FAILED、CANCELED，详情见 message。单次任务失败后不重试。控制模式或代次改变会取消任务。取消请求的返回仅表示已接收，停止结果以任务状态为准。取消不会自动松爪、回位或清除已附着的矿。

空闲时 YOLO 实时检测，ICP 等待锁框。规划或启动时通过 `TargetLock` 传递 token、layout、samples 和新增的 uint32 target_index。单矿只计算指定框，其他框保留原编号。多矿计算整组框。锁定消息的 detection.id 为 `locked:<index>:<token>` 或 `layout:<samples>:<token>`。取矿收到五帧有效结果立即解锁，后续使用快照。兑矿仍保持原有采集流程。**新消息和服务要求所有机器同步构建和重启。**

单矿需要检测框数量大于目标下标，多矿至少三个框。锁定后同一帧最多由 `icp_workers=3` 个工作线程并行处理。每个框复用本次锁框内上帧的成功位姿，重新初始化时使用单向 PCA，主轴退化时才使用质心和固定翻转。单矿不保证已区分大小头。多矿利用径向布局确定朝向。

取矿 `VisionFrame.roi_ids` 与 `targets.poses` 逐项对应。其他框配准失败不会改变所选目标或中断其采样，所选框缺失时清空连续样本。框号只在同一锁框代次内有效，与六矿布局编号无关。兑矿的 `roi_ids` 为空，仍按位姿数组下标选取。

### 取矿配准验收与坐标系

配置在 [icp_registration.yaml](ros2_ws/src/vision_nodes/icp_registration/config/icp_registration.yaml)。旧的 `fitness_threshold` 和 `max_fitness_score` 已移除。ICP 迭代仍使用 `max_corr_dist`，收敛后将每个观测点变换回模型系，查询最近 CAD 点。以下是首版调试值，尚待真机标定。

| 参数 | 初值 | 作用 |
|---|---:|---|
| `inlier_distance` | 0.012 m | 最近邻距离不超过该值的观测点计入内点 |
| `max_registration_rmse` | 0.007 m | 内点均方根距离上限 |
| `min_inlier_ratio` | 0.55 | 内点占滤波后观测点的最低比例 |
| `min_axis_coverage` | 0.5 | 模型 Z 轴等分为 10 段，内点最近邻覆盖的段数占模型非空段数的最低比例 |

ROI 日志中的 `rmse` 为内点均方根误差，`capped` 为截断误差，单位 mm。`init`、`attempts`、`iter` 分别记录最终初值来源、ICP 次数和累计迭代次数。图像叠加整帧上限为 8000 点。移除 `min_direction_gap` 和双向评分。

`target_frame` 控制调试位姿、点云和物体 TF 的参考系。取矿业务统一由 `base_frame` 指定，替代旧的 `layout_frame`，需与 MTC 的 `robot.base_frame` 一致。单独启动视觉缺少手眼 TF 时仍可查看相机系调试输出，业务帧不就绪，不以最新变换替代采集时刻的变换。多矿采集时 `/session` 只传代次和就绪状态，位姿走 `/layout`。快照解锁后到任务结束前，MTC 不累计空闲预览样本。

默认 `max_range=1.0` m，`max_data_age` 和 `pick.max_target_age` 均为 2 秒，叠加时效 1.5 秒。五帧采集默认共用 5 秒，`config/1.json` 同样使用 5 秒。采样时限独立于每颗矿的规划预算。

## 手动与自动三矿

包内 YAML 默认单矿，`config/1.json` 开启多矿，两者均使用模拟硬件。单矿调试使用 [single_pick_step.json](config/single_pick_step.json)。mode 2 下，复用现有 RViz 按钮和执行参数。mode 3 仍执行兑矿抓柱。真机与模拟串口统一使用 [V0.5 通信协议](ros2_ws/src/serial_driver/通信协议.md)，不兼容旧版。上下行 GRIP 统一为 0 张开、1 闭合，旧版 255 已停用。所有模式固定上位机发送 19 字节、接收 33 字节。多矿自动模式下，可用反馈帧偏移 30 处的 START 上升沿启动任务。MCU 需同步升级，单矿和兑矿的新字段填 0。多矿前两次拔离后以 1、2 轮次握手，双方清零后再接管。真实 MCU 尚未验证。

| execution.automatic | execution.mode | RViz 操作 |
|---|---|---|
| false | step | 整轮点一次「规划」，每矿点「执行」→「下一阶段」→「下一阶段」 |
| false | auto | 整轮点一次「规划」，每矿点一次「执行」，连续完成该矿的三个阶段 |
| true | 忽略 | 点一次「启动」跑完整轮 |

手动模式下，「规划」采集一次六矿快照并规划第一矿。前两矿拔离成功立即自动请求存矿，无需额外点击。存矿完成、场景解除附着、控制器交还并收到新关节反馈后，自动规划下一矿。面板再次显示「规划就绪」后，可重播当前矿轨迹，点「执行」才开始下一矿。第三矿拔离即成功，保持附着。取消结束整轮。新一轮取矿 plan/start 约定实际空手，先清理上一轮的活动矿场景，不会松爪。

RViz 面板的规划诊断来自 [PickDiagnostics](ros2_ws/src/engineer_msg/msg/PickDiagnostics.msg)。可执行 `ros2 topic echo /engineer_mtc/pick_diagnostics` 查看完整计数、关节行程、预抓取绕行比和分段时间。取矿沿用宽松碰撞许可，后续任务起点使用相同许可。相对跳变倍率 2.5 和单关节步长上限 10° 在原始笛卡尔 IK 序列上检查。以上配置没有验证真实机械限位、邻矿或自碰撞。

### RViz 手动分步调试

使用 [multi_pick_step.json](config/multi_pick_step.json) 分别在两个终端启动。此示例为模拟硬件，眼在手上的相机需与模拟初始姿态及外参一致。

```bash
./run.sh --config config/multi_pick_step.json mode:=mtc
./run.sh --config config/multi_pick_step.json mode:=vision
```

待视觉就绪后，在「MTC 控制」面板点「规划」。如需每矿连续执行，将同一配置中的 `execution.mode` 改成 `auto` 并重启。两个独立终端保持 `debug: true`。

### 无相机离线验证

先在工程根目录执行 `./build.sh`。消息和服务有变动，所有消费者需同步重编重启。以下命令使用单独的本机 ROS 域，请确认该域没有其他机器人节点。

```bash
source ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
python3 tools/tests/multi_pick_smoke.py cloud
```

脚本启动项目 MoveIt、MTC、模拟串口和 ICP 节点，用合成的四个 ROI、模型点云、相机内参和 TF 替代真实检测器和相机。图像中仅包含 0、1、2、5 号矿，4 号由布局恢复。收到解锁后停止视觉输入。成功时打印 `PASS cloud`，各进程日志路径打印在开头。可将 `cloud` 换为 `sparse` 测稀疏点云，或用 `success` 直接注入布局并重放旧存矿请求。用 `roi` 验证单矿指定框与其他框交替缺失时的采样。多矿手动用例包括 `multi_step`、`multi_continuous`、`multi_preview`、`multi_cancel` 和 `multi_fail`。另有 `fail`、`timeout`、`cancel`、`stale`、`plan_fail`、`manual`、`pick`、`exchange`。

### 使用相机和模拟串口自动执行

在两个终端分别运行以下命令。此配置开启调试覆盖，只模拟机械臂，不会让实物运动。眼在手上的相机必须与模拟的初始关节角及外参相符。

```bash
./run.sh --config config/multi_pick.json mode:=mtc
./run.sh --config config/multi_pick.json mode:=vision
```

待视觉就绪，在 RViz 选择启动，或在已加载工作区和 `tools/internal/ros_env.sh` 的终端调用 `ros2 service call /engineer_mtc/start std_srvs/srv/Trigger '{}'`。组合启动时只运行一次，避免重复启动。

- `pick.multi_target=true` 和 `execution.automatic=true` 启用三矿。`pick.pick_order` 是三个不同的 0～5 编号，默认 `[1, 2, 4]`。初始画面上方为 0，顺时针编号。底盘与资源站整轮保持相对静止。
- `TargetLock` 的 `layout` 和 `samples` 指定采集类型和帧数。多矿锁框后使用新点云，依据采集时间的手眼 TF 在 `base_link` 拟合正六边形。中心和半径按三维位置求解，轴线用于匹配验收，矿 +Z 统一朝内。局部 X 沿背向相机的平面法向。默认至少 3 个有效观测、5 帧融合、5 秒采样预算。非零 `hexagon_nominal_radius` 指中心至矿腰部原点的实际距离（米），0 表示估计。原二维后处理开关已移除。
- `/vision/icp/object_poses/layout` 发布 `MineralLayout`。只使用本次 token 且 valid 的完整结果。observed 和 observation_count 表示窗口内各帧直接匹配矿位的并集，fitting_error 为位置残差均方根（米），不能表示绝对标定误差。RViz 的 `/engineer_mtc/layout_markers` 显示初始快照，绿色为直接观测，橙色为推算，箭头朝向小头。MTC 按配置从完整六矿选取目标。
- `/engineer_mtc/task_status` 整轮保持同一 task_id。pick_index 为 1～3，target_id 为矿位，stage 为当前单矿动作阶段。前两次拔离后进入 WAITING_STORAGE（10），确认存放、场景清除、控制器和新关节反馈就绪后重新规划。第三次拔离保持附着并进入 SUCCEEDED。失败、超时或 cancel 结束整轮，不自动重试。
- 存矿请求走 `/serial_driver/storage_request`，进度通过 `/serial_driver/status` 的 storage_* 字段反馈。任务、采集代次和存矿轮次必须一致。模拟器等待控制器释放关节，插值至 mock_storage_first 或 mock_storage_second（六轴 rad，默认均回零），打开夹爪，再由控制器从反馈位置重新接管。mock_storage_seconds 默认 0.8 秒，mock_storage_fail_round 可设 1 或 2 注入失败，pick.storage_timeout 默认 10 秒。
- 模拟存矿仅验证交接。未实现邻矿、车上已存矿的碰撞建模，也未规划模拟存矿的避碰轨迹。初始位置、实物手眼外参、真实半径和夹持精度须单独验证。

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

[工具索引](tools/README.md) 汇总了模型预览、资源生成、集成测试、离线基准和自启动管理命令。正式启动脚本依赖 `tools/internal/`。在终端切换到工程通信域可执行 `source tools/internal/ros_env.sh`。

运行 `./tools/preview/robot.sh` 打开当前 `assets/engineer/arm.urdf`。RViz 显示完整模型及坐标系名称，X/Y/Z 轴分别为红/绿/蓝；展开左侧 TF 的 Frames 可查看各坐标系的位置、方向和父子关系。另一个 Joint State Publisher 窗口可拖动滑块调整关节角度，旋转关节数值单位为弧度，模型和坐标系会同步更新。此工具仅发布预览关节状态和 TF，使用独立本机 ROS 域。
