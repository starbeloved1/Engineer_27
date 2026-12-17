# 三矿取矿读码与现场调试

[多矿离线规划基准](tools/benchmark/README.md) 可直接回放 21:28 的实车布局，比较各阶段计划时间，无需启动相机和串口。

适用场景为 D435 实拍、模拟关节和模拟存矿，无下位机。先读懂一次「规划」，再用同一套配置做现场实验。想直接开机可以跳到[现场操作](#现场操作)。

**一次任务只看一次矿架，保存六个位姿，按顺序规划三次。** 每次规划都要把当前矿从预抓取算到拔离。前两次拔离后，模拟下位机负责存矿。首矿开始执行时，MTC 在后台按两次存矿的约定返回位依次规划后两矿。收到存完反馈并交还控制权后，MTC 核对现场再接管对应轨迹。第三次拔离就结束。

### 首矿和后两矿分别在什么时候计算

1. 首矿使用采样结束后读取的实际关节和场景。模型、碰撞几何与规划管线在节点启动时初始化。只点「规划」时，后两矿保持待规划。
2. 首次「执行」或自动进入执行时，[PlanQueue](ros2_ws/src/engineer_mtc/src/multi_pick/plan_queue.cpp) 启动一个后台线程。每颗矿使用独立场景，复用同一份六矿布局与场景基线。后台不改变活动矿、任务阶段、轨迹预览或串口指令。手动等待下一阶段时可继续计算。
3. 存矿交接后先检查轮次、控制权、新鲜关节、附着物与碰撞场景。起点按关节名比较，六轴偏差阈值 0.1 rad，预测夹爪张开。通过就取缓存，仍在规划则等待原尝试。偏差或场景变化会作废该矿及后续缓存，当前矿按实测状态重算一次。执行仍做原有起点检查。
4. 后台提前无解时，当前矿仍可正常取完、存完。在交接到失败矿时结束本轮，不跳矿。取消会停止预规划并清空缓存。`pick.background_planning=false` 可改回存完后再规划。

### 模拟下位机启动

使用 `config/multi_pick.json`，确认模拟硬件 mode 2、多矿、自动和视觉就绪。可以点 RViz「启动」，也可以在相同 ROS 域依次发送以下模拟电平。第三条命令让电平回到 0，方便下次触发。

```bash
ros2 topic pub --once /serial_driver/mock_start std_msgs/msg/UInt8 '{data: 0}'
ros2 topic pub --once /serial_driver/mock_start std_msgs/msg/UInt8 '{data: 1}'
ros2 topic pub --once /serial_driver/mock_start std_msgs/msg/UInt8 '{data: 0}'
```

真机从 V0.4 串口反馈帧读取 START。Foxglove 中查看 `/serial_driver/status` 的 `start` 电平和 `start_sequence` 上升沿计数。计数增加表示驱动收到了触发，是否受理看 RViz 任务号。持续发 1、忙时触发、切换模式均不会补启动。手动、单矿和兑矿仍用原有入口。

## 跟着一次「规划」读代码

### 1. 从按钮到任务

从 [RViz 面板](ros2_ws/src/sim_controller/src/mtc_panel.cpp#L16) 跳到 [服务注册](ros2_ws/src/engineer_mtc/src/node/mtc_node.cpp#L121)，再看 [TaskManager 的 request](ros2_ws/src/engineer_mtc/src/node/task_manager.cpp#L50) 和 [run](ros2_ws/src/engineer_mtc/src/node/task_manager.cpp#L151)。先找 `target_.prepare(2, true)`、`publishLayout`、`multi_.begin` 这三处。它们分别负责拿六矿结果、给 RViz 画布局、开始按顺序取矿。

服务返回「已受理」只说明任务已创建。看 [TaskStatus](ros2_ws/src/engineer_msg/msg/TaskStatus.msg) 的 `phase` 和 `message` 才知道当前进度和失败原因。比如第二颗刚规划好时，应该看到下面这组数值。

| 字段 | 值 | 含义 |
|---|---|---|
| task_id | 与第一颗相同 | 一整轮共用一个任务号 |
| task_type / multi_target | 1 / true | 仍然是 PICK |
| pick_index / pick_total | 2 / 3 | 当前取第几颗，从 1 数起 |
| target_id | 2 | 初始画面右下的物理矿位，编号从 0 开始 |
| phase | 2 即 READY | 等待点「执行」 |

`stage` 是当前矿内部的动作阶段。第三颗时 `pick_index=3`、`target_id=4`，比第二颗更容易看出区别。

### 2. 从实时框到单矿配准

[TargetProcessor::prepare](ros2_ws/src/engineer_mtc/src/node/target_processor.cpp#L252) 发起锁框请求，带本轮 token、是否需要布局、采样数量和单矿框号。[视觉会话](ros2_ws/src/vision_manager/vision_manager/__init__.py) 和 [YOLO 节点](ros2_ws/src/vision_nodes/yolo_detector/yolo_detector/yolo_detector_node.py#L202) 负责固定框。平时实时检测，手动点「规划」或自动点「启动」后，在满足数量的新画面上锁定整组框。单矿须出现指定下标的框，多矿至少 3 框。固定的是像素区域和框号，深度点云仍持续更新。锁到坏框可取消重采。

接着读 [ICP 节点 receiveCloud](ros2_ws/src/vision_nodes/icp_registration/src/icp_registration_node.cpp#L345)。沿一只框看点云如何投到图像、截取 ROI、过滤、降采样、[配准](ros2_ws/src/vision_nodes/icp_registration/src/icp_registration_node.cpp#L526) 和[转换到基座系](ros2_ws/src/vision_nodes/icp_registration/src/icp_registration_node.cpp#L656)。单矿和多矿共用这些计算。

在 [registration.cpp](ros2_ws/src/vision_nodes/vision_core/src/registration.cpp#L125) 里先看 `runIcp` 如何验收，再看 `registerClouds` 如何选初值。锁框后优先复用同一会话、同一框上次成功的姿态。重新初始化时用 PCA 最长主轴，只尝试一个方向。符号优先跟随前次轴线，首次让绝对值最大的坐标分量为正。主轴不明显时回退到质心和 180° 翻转。

**在 RViz「视觉诊断」先看通过数和未通过的框，再看误差和覆盖。** 收敛只表示迭代结束。少量点贴得很准也可能只贴到一个端面。单矿不判别大小头，多矿借助六边形的径向关系定向。

### 3. 从四颗可见矿得到六个物理矿位

单矿用 `pick.target_index=0` 选锁定的检测框。多矿走 [estimateLayout](ros2_ws/src/vision_nodes/vision_core/src/layout_estimator.cpp#L70)，用位置和轴线拟合共面正六边形，再按初始相机画面编号。下图中的数字与 YOLO 框号无关，也不会跟着 RViz 视角转动。

```text
             0
       5           1  ← 第一颗
       4           2  ← 第二颗
       ↑     3
     第三颗
```

[矿位姿态](ros2_ws/src/vision_nodes/vision_core/src/mineral_layout.cpp) 统一为小头朝中心，+Z 向内，大头沿 −Z 向外。[LayoutWindow::push](ros2_ws/src/vision_nodes/vision_core/src/layout_estimator.cpp#L188) 融合连续稳定帧。拟合失败清空窗口，偏移超限从当前帧重新累计。看 [MineralLayout](ros2_ws/src/engineer_msg/msg/MineralLayout.msg) 的 `valid`、`samples`、`observed[6]`、`radius` 和 `fitting_error`。距离单位都是米。

在 JSON 的 `parameters.icp_registration` 下可加 `"observed_position_weight": 0.5`。已观测矿的位置为模型中心加上权重乘以观测均值与模型中心之差。默认 1 使用观测均值，0 使用拟合位置。缺测槽始终用模型。观测轴线按向心方向统一正负后融合，位置权重不参与编号、残差或姿态计算。

例如只看到 0、1、2、5 时，4 可以靠布局补出。RViz 绿色代表采样期间直接匹配过，橙色代表推算。当前允许取推算位，验证时要单独记录它的偏差。视觉不知道准备取哪三颗。

### 4. 从六个位姿到一颗矿的轨迹

| 读哪里 | 带着什么问题读 |
|---|---|
| [multi_pick/workflow.cpp](ros2_ws/src/engineer_mtc/src/multi_pick/workflow.cpp) | 如何保存初始布局、选出 1、2、4，何时需要存矿？ |
| [pick/planner.cpp](ros2_ws/src/engineer_mtc/src/pick/planner.cpp#L68) | 先对每个预抓取构型验证直线接近和拔离，再让 OMPL 到达同一组关节角，比较两段总代价。 |
| [pick/task.cpp](ros2_ws/src/engineer_mtc/src/pick/task.cpp) 与 [motion_stages.cpp](ros2_ws/src/engineer_mtc/src/shared/motion_stages.cpp) | 怎么把取矿动作搭成 MTC 任务？哪些是共用的运动阶段？ |
| [mtc_solver.cpp](ros2_ws/src/engineer_mtc/src/shared/mtc_solver.cpp#L11) | 已搭好的任务如何调用 task.plan 并导出解？取矿每个固定子任务只请求一个解，外层管理完整候选。 |
| [TaskManager::runExecution](ros2_ws/src/engineer_mtc/src/node/task_manager.cpp#L318)、[task_executor.cpp](ros2_ws/src/engineer_mtc/src/node/task_executor.cpp)、[pick/execution.cpp](ros2_ws/src/engineer_mtc/src/pick/execution.cpp) | 谁决定暂停或继续，谁执行轨迹，谁确认场景中的矿已附着？场景附着只能验证软件状态。 |
| [模拟硬件](ros2_ws/src/serial_driver/src/engineer_hardware.cpp) | 前两次 PICK_DONE 后如何模拟存矿、松爪、回报 STORE_DONE 并交还控制？ |

## 参数怎么改

先看 [multi_pick_step.json](config/multi_pick_step.json)。两种启动模式下，[启动解析器](tools/internal/read_startup_config.py) 把 JSON 的 `parameters` 覆盖到各包 YAML。调试时建议复制一份 JSON，只改需要对照的字段，两个终端都指定同一份文件，重启受影响的进程。不要改生成的 `.cache/startup`。**保留 debug=true 和 use_mock_hardware=true**，这样可以分开启动视觉和模拟控制。单矿用 [single_pick_step.json](config/single_pick_step.json)，默认只算 0 号框。

| 参数 | 分步配置 | 控制什么 |
|---|---|---|
| 命令行 mode | mtc 或 vision | 当前终端启动哪组节点 |
| serial_driver.mock_mode | 2 | 模拟下位机反馈取矿模式，3 为兑矿 |
| engineer_mtc.pick.multi_target / pick_order | true / [1,2,4] | 要求六矿布局，指定取矿顺序 |
| engineer_mtc.execution.automatic | false | 手动用「规划」，自动用「启动」 |
| engineer_mtc.execution.mode | step | 手动时每阶段暂停，auto 则每颗点一次「执行」。全自动忽略此项 |

### 视觉参数按处理顺序看

以下键分别放在 `parameters.yolo_detector` 和 `parameters.icp_registration` 下。先保留默认值拍一组基线，每次只改变一个变量。

| 来源 | 默认值 | 现场判断 |
|---|---|---|
| [YOLO](ros2_ws/src/vision_nodes/yolo_detector/config/yolo_detector.yaml) | conf_thres 0.7，iou_thres 0.45，imgsz 640，device gpu | 漏检先看原图、反光和遮挡。锁框后刷新 10 Hz，采样进度取决于有效点云 |
| [ICP](ros2_ws/src/vision_nodes/icp_registration/config/icp_registration.yaml) 取点 | max_range 1.0，min_points 80 | 按相机到每个点的欧氏距离切掉远点。画面边缘可能先被截掉，滤波前后都要够点 |
| 点云过滤 | voxel_size 0.006，sor_mean_k 20，sor_std_mul 2.0 | 若原始 ROI 足够而过滤后太稀，可单独试 0.003 m 并比较耗时。SOR 单多矿共用 |
| ICP 搜索 | max_corr_dist 0.02，max_icp_iter 120，use_prev_init true | 20 mm 是求对应点的搜索距离，验收另算 |
| ICP 验收 | inlier_distance 0.012，max_registration_rmse 0.007，min_inlier_ratio 0.55，min_axis_coverage 0.5 | 12 mm 内算内点，内点均方根误差上限 7 mm，内点比例至少 55%，沿模型 Z 轴至少覆盖一半有效分段 |
| 并行 | icp_workers 3 | 同一帧最多并行处理三个 ROI。对比 1、2、3 线程时使用相同的机位和距离，记录 frame_ms |
| 布局 | hexagon_min_observations 3，hexagon_nominal_radius 0.0 | 至少 3 个有效观测。0 表示估计矿架中心到矿腰原点的半径，合成测试的约 110 mm 不能当实测尺寸 |
| 布局验收 | layout_max_residual 0.015，layout_max_axis_deg 25，layout_stability 0.01 | 分别限制单矿位置残差、轴线夹角、窗口内对应矿位偏移。后者超过 10 mm 会重新累计 |

### 取矿运动与夹爪

单矿、多矿、独立存矿和兑矿的所有运动阶段统一使用 `robot.velocity_scaling` 与 `robot.acceleration_scaling`，范围 (0, 1]，默认均为 1.0。六轴规划上限为 2 rad/s 和 4 rad/s²。低速联调可以将两项均设为 0.5，此时名义上限为 1 rad/s 和 2 rad/s²。旧的 `pick.*_scaling` 不再生效。固定闭爪保持时间和下位机自主存矿不随比例改变。

- `pick.time_priority=true` 按完整计划动作时长选优，同时间取原代价较低者。关闭时恢复按原代价选优。候选的 `motion_seconds` 单位为秒。
- `pick.parallel_open=true` 将张开目标合入预抓取运动，由 MoveIt 同时下发到两个控制器。关闭时单独开爪。接近后立即发送闭合目标并保持 `pick.close_wait=0.3` 秒，之后附着并拔离。控制器确认与切换还会占用时间，保持时间不代表夹紧反馈。
- [串口 V0.4](ros2_ws/src/serial_driver/通信协议.md) 上下行 GRIP 均为 0 张开、1 闭合。GRIP_STATE 保留。ROS 虚拟关节仍为 0.01 m 张开、0 m 闭合。旧固件必须同步更新。
- 真实机械能力和带载夹紧时间还需实测。2/4 是时间参数化输入，轨迹采样峰值可能超过名义上限。联调前先核对执行诊断和实际关节跟踪。

### 规划和模拟参数

[engineer_mtc.yaml](ros2_ws/src/engineer_mtc/config/engineer_mtc.yaml) 中以下参数位于 JSON 的 `parameters.engineer_mtc` 下。

- `execution.target_wait_timeout=5.0` 秒覆盖锁框和连续五帧采样，当前 `config/1.json` 同样为 5 秒。YOLO 就绪时效 1 秒，ICP 输入与 MTC 最新目标时效各 2 秒，单矿五帧历史窗口 5 秒。
- `robot.tip_to_tcp_xyz=[0.12,0,0]` 是末端到工具中心的固定偏移。`pick.pregrasp_distance=0.12` 是沿 TCP +X 前进前预留的距离。两个 12 cm 含义不同。`pick.extraction_distance=0.15` 沿矿的 −Z 拔离，`pick.cartesian_step=0.005` 是直线插值步长。
- 多矿扫描车辆侧 `approach_half_angle_deg=30`、`approach_step_deg=10` 共七个角度，单矿只用 0°。打开 [grasp_candidates.cpp](ros2_ws/src/engineer_mtc/src/pick/grasp_candidates.cpp) 查看姿态生成、关节构型去重和绕行统计。
- `max_ik_solutions=20` 为每方向搜索上限。每个有效构型尝试 `paths_per_ik=2` 条独立路径，每次 OMPL 的 `planning_attempts=10`、`planning_time=5` 秒。完整解上限 `max_pick_candidates=20`，多矿首矿 `first_pick_timeout=5` 秒，后两矿与单矿共用 `planning_total_timeout=7` 秒，每颗独立计时。单次 OMPL 最多使用剩余预算。到时有完整解就选优，否则失败。
- `first_pick_early_stop=true` 只作用于多矿首矿。`min_pick_candidates=8` 后，若连续 `stagnation_rounds=2` 个有效轮次的最优指标（默认时长，关闭时间优先时为代价）相对上一次明显改善的指标降幅均不足 `min_cost_improvement=0.02`，提前返回。只计新增完整候选的轮次。预算和候选上限独立生效。
- `jump_threshold=4.0` 比较相邻关节状态距离与平均步长。`max_joint_step_deg=10` 检查每个原始 IK 步长，两者都在时间参数化之前判定。保持现有取矿碰撞豁免，基准 ACM 接触样例在规划诊断中可见，真实机械干涉仍需另外验证。
- `pick.storage_timeout=10.0` 秒包括交还控制。[serial_driver.yaml](ros2_ws/src/serial_driver/config/serial_driver.yaml) 的 `mock_storage_seconds=0.8`、`mock_storage_fail_round=0` 表示模拟正常存矿。`storage_first` 和 `storage_second` 按 link_1_joint 到 link_6_joint 排列，单位 rad，默认全零。模拟硬件与 MTC 共用这两个返回位，兼容旧 mock_ 前缀。真实回位由下位机负责。

## 现场操作

### 先对齐真实相机与模拟机械臂

[相机挂在 link_3](assets/engineer/arm.urdf#L176)。没有下位机时，TF 用模拟关节角。若有实际静止角度，在 JSON 的 `parameters.serial_driver` 里设置 `mock_initial_positions`，顺序为六个关节角（弧度）和夹爪虚拟关节（米），默认七个 0。尤其核对前三轴和相机安装外参。手持相机、安装偏差未知或关节角不匹配时，可以验证六边形相对几何和软件流程，不能据此判定真车可达性。

采集期间保持相机和矿架静止，整轮保持底盘与矿架相对位置不变。模拟执行后，虚拟手臂会带着 TF 移动，实物相机仍停在原处。此时应看保存的六矿布局和轨迹，实时点云与虚拟手臂可能错位。

### 启动和观测

在 Engineer_27 根目录开两个启动终端。新机器或构建落后时先运行 `./build.sh`。关闭占用 D435 的 Viewer。以下为同机运行，各终端都可先执行 `export ROS_LOCALHOST_ONLY=1` 隔离局域网中的其他机器人。

**终端 A** 启动模拟机械臂和 RViz。确认日志显示硬件为 mock。

```bash
./run.sh --config config/multi_pick_step.json mode:=mtc
```

**终端 B** 启动实拍取矿视觉。这台开发机已验证下面的 Python 可用 GPU 加载 best.pt。换机器时使用该机的解释器，若默认环境已满足依赖可省略 yolo_python。

```bash
./run.sh --config config/multi_pick_step.json mode:=vision yolo_python:="$HOME/miniforge3/envs/engineer/bin/python3"
```

**可选的终端核对**。硬件模式和原始布局可用以下命令复核。日常诊断直接看 RViz。

```bash
source ros2_ws/install/setup.bash
source tools/internal/ros_env.sh
ros2 topic echo /serial_driver/status --once
# 预期 use_mock_hardware=true、mode=2、feedback_valid=true、tx_enabled=true
ros2 topic echo /vision/icp/object_poses/layout
```

若在 Jetson 跑节点、电脑跑 RViz，A 追加 `use_rviz:=false`，电脑用同版本工作区运行 `./run_rviz.sh`。两机允许跨机 ROS 通信，保持相同 ROS_DOMAIN_ID（脚本默认 6），确保域内没有另一套同名控制节点。

### 第一轮只看实拍

Foxglove 连接 `ws://127.0.0.1:8765`，远程换为视觉机 IP。可自行用 `/serial_driver/status` 和 `/joint_states` 配置下位机反馈和关节面板。先订阅图像，再观察几秒。取矿任务状态看 RViz，默认桥接列表未包含 MTC 全部话题。 **空闲时只看实时框。** 提前订阅点云，再点规划。五帧采完立即解锁并清空点云显示，RViz 仍保留本轮诊断。需要回放点云时请录制话题。

| 看什么 | 话题 | 怎么判断 |
|---|---|---|
| 框与橙红色投影 | /vision/visualization/image/compressed | 目标是否漏框、框到相邻矿，投影是否贴轮廓。模型只在采集窗口内叠加 |
| 原始框内点、过滤后点 | /vision/icp/roi_cloud、/vision/icp/target_cloud | 比较有无截断、背景、离群点和过度稀疏 |
| 配准模型 | /vision/icp/raw_aligned_cloud、/vision/icp/aligned_cloud | 用 camera_link 查看原始配准和方向处理后的模型，分别与实测点叠看 |
| 六矿结果 | /vision/icp/object_poses/layout | 点规划后才产生，业务坐标系为 base_link。多矿期间 session 消息中的 poses 为空是正常的 |

### 第二轮只规划

RViz「MTC 控制」点 **规划 → 等待规划就绪 → 重播规划（仅预览） → 取消任务**。保持机位重复 3～5 次。第一次规划只预览 1 号矿，检查编号有没有跳一格、绿色和橙色分布、半径是否稳定、拔离方向是否向外。记录每次最终有效结果，尤其是 4 号推算位。预览不会推进任务。

「MTC 控制」下方两个页签可以滚动，采样时显示「视觉诊断」，收到当前矿位第一份规划诊断后切到「规划诊断」。随时可以切回视觉页。更换任务清空旧结果，同一轮切换矿位保留视觉快照。

- **视觉诊断** 使用 [IcpDiagnostics](ros2_ws/src/engineer_msg/msg/IcpDiagnostics.msg)，话题为 `/vision/icp/object_poses/diagnostics`。按 TaskStatus.vision_token 匹配锁框代次。采样进度、半径、残差和实测矿位属于多矿布局，单矿采样进度看面板上方任务状态。框号对应检测数组，与六矿编号分开。表中点数为体素下采样后数量，误差为 RMSE。下滚看原始点数、滤波、初值、迭代、耗时及异常。整帧时间不能用各框耗时相加。无点云输入时没有新帧，先看任务状态和锁框提示。
- **规划诊断** 使用 [PickDiagnostics](ros2_ws/src/engineer_msg/msg/PickDiagnostics.msg)，话题为 `/engineer_mtc/pick_diagnostics`。按 task_id、vision_token、pick_index 和 plan_attempt 匹配。多矿上方三行来自 `/engineer_mtc/pick_queue_status`，显示矿位、前后台状态、候选数和耗时。下拉框可跟随当前矿或固定查看一颗。后台结果不切换当前预览。勾选「展开规划详情」看各阶段和关节数据。先看唯一 IK、接近、拔离、OMPL 和完整候选数，再看选中角度、代价、关节行程与绕行。预抓取各关节累计行程由弧度转为度显示。绕行系数为预抓取 TCP 路长除以直线距离，直距近零显示破折号。底部保留部分失败类别的首个样例及基础碰撞矩阵接触样例。基础接触仅供排查，不能据此判定轨迹被拒绝。
- 两个诊断话题都保留最近一条，独立于日志开关。跨机调试时两端同步构建消息、节点和面板，重启对应进程。

### 第三轮分步走完

重新点一次「规划」。之后每次都等面板进入相应状态再点。

| 当前矿 | 规划就绪点「执行」 | 等待下一阶段点「下一阶段」 | 再点「下一阶段」后 |
|---|---|---|---|
| 1 右上 | 去预抓取 | 前进夹紧、附着 | 拔离，自动模拟存矿，校验并接管 2，停在规划就绪 |
| 2 右下 | 去预抓取 | 前进夹紧、附着 | 拔离，自动模拟存矿，校验并接管 4，停在规划就绪 |
| 4 左下 | 去预抓取 | 前进夹紧、附着 | 拔离，任务成功，保持附着 |

整轮共一次「规划」、三次「执行」、六次「下一阶段」。不用点「持矿存车规划」。失败或取消结束本轮，保留现场状态。第三颗拔离后立即成功，保留场景附着。下次从外部调用取矿 plan 或 start 时按空手开始，只清理指定活动矿的附着和世界模型，不驱动夹爪。实车需确保已空手。执行停止尚未确认时仍拒绝启动。内部交接、持矿存车和兑矿不走这条清理路径。

最后再试全自动。停止 A，改用 `./run.sh --config config/multi_pick.json mode:=mtc`，点「启动」。[自动配置](config/multi_pick.json) 与分步配置的视觉设置相同。如已另存调参版本，请在该版本上改 `execution.automatic=true`，保留自己的角度和视觉参数。

## 卡住时从哪查

| 现象 | 第一项检查 |
|---|---|
| 画面正常，等待锁框 | 是否同时有至少三个合格框。视觉就绪仅说明链路状态 |
| 已锁框，采样始终为 0 | 看点云、单框 ICP、可用轴线是否够三颗，再查 base_link 到 camera_link 的 TF |
| 采样在 1～4 来回跳 | 固定机位，检查坏框和残差。可将 icp_registration.log_every_n 从 10 暂调至 1 看每帧 ROI 日志。点数太少可能在打印前就被跳过 |
| 布局稳定但整体偏移 | 查模拟初始角、相机外参和坐标系。相对六边形拟合好不能证明基座坐标正确 |
| 规划中失败 | 记下 target_id 和 message，区分预抓取不可达、夹紧前进失败和拔离失败。第二三颗还要核对存完后的模拟起点 |
| 等待存矿后失败 | 查模拟反馈、mock_storage_fail_round 和控制交还，先别改 ICP |

终端 C 停止 echo 后可按需单独运行下列命令，持续输出的命令用 Ctrl+C 结束。

```bash
ros2 topic hz /camera/camera/depth/color/points
ros2 topic hz /vision/yolo/detections
ros2 run tf2_ros tf2_echo base_link camera_link
ros2 topic echo /engineer_mtc/task_status
```

**建议每轮留一行记录**，写下机位和关节角、可见矿数、五帧耗时、observed、radius、fitting_error、失败矿号与 message，并保留初始画面和 RViz 截图。今晚可以验证视觉重复性与模拟流程。真实存矿回位、夹持效果和邻矿干涉还需要另做验证。

## 本机回归和现场复测

在根目录构建后，用单独的隔离终端运行。测试载入模拟机械臂、合成点云或注入的布局，不能代替实拍验证。

```bash
source ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
python3 tools/internal/tests/multi_pick_smoke.py cloud
python3 tools/internal/tests/multi_pick_smoke.py multi_step
python3 tools/internal/tests/multi_pick_smoke.py multi_budget
```

- `cloud` 用合成四框跑完三矿，并验证两次后台命中。2026-12-15 本机一轮首矿约 0.51 s，三次规划计算合计约 1.54 s，前台规划和取用合计约 0.52 s。未计入视觉采样、节点启动、执行和存矿时间。实车需单独测量。
- `serial` 关闭后台规划，`nonzero` 测试非零返回位，`replan` 让模拟反馈偏离预测，`scene_change` 在规划后增加场景物体。后两项都要求第二矿重算并重新预规划第三矿。
- `forecast_fail2`、`forecast_fail3` 注入对应矿位不可达，验证完成前面各次存矿才终止。`background_cancel` 和 `multi_pause_cancel` 分别检查后台求解和手动暂停时的取消。`brief` 检查关掉候选明细后保留选中解轨迹指标。
- `multi_budget` 把预算缩短到 2.5 秒并扩大候选上限，用于验证到时能从已有完整候选中选优。预算按求解边界检查，进程调度和正在返回的求解调用会产生少量额外时间。
- `place` 用正式槽位单独测试持矿存车。已观察到候选超出串口 ±180° 导致规划失败。`place_fixture` 用近端测试槽、不同入槽和退爪距离以及扩大的存矿任务搜索上限，验证过放置和回位。两者都与多矿流程中的下位机存矿握手分开。
- 三框合成点云测试可在上述终端运行 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONNOUSERSITE=1 python3 -m pytest -s tools/internal/tests/test_icp_frames.py`。本机 1、2、3 个工作线程得到相同半径和拟合误差。现场固定机位，每种线程数各测至少十次，记录五帧总耗时、失败次数、首帧与复用帧耗时。重点看 `attempts`、`iter`、`frame_ms` 和布局重置原因。建议用 `log_every_n=1` 短时采样，再恢复默认值。

## 自动诊断记录

同步代码后运行 `./build.sh` 并重启进程。沿用原来的 `./run.sh`，不需额外启动记录器。同工作区、同 ROS 域的视觉与 MTC 共享一个记录进程，先启动任意一端都可以，最后一个参与的启动器退出后结束批次。不同机器各自写本地目录。只开视觉时每秒约两次记录 YOLO 检测框，锁框后才有 ICP，独立采集按 token 存入 `capture_token_*`。没有 TaskStatus 时不会生成虚构任务。

任务摘要里，`planning_compute_seconds` 累计每次尝试的耗时，包括后台和已失效的尝试。`planning_blocking_seconds` 统计前台规划与交接取用结果的时间。两者有重叠，不能直接相加。再看 `background_hits`、`background_misses`、`background_wait_seconds`、`replan_count` 和 `replan_reasons`。初始化耗时只发生在节点启动时，task_create、task_init 和诊断耗时与阶段耗时重叠。

RViz 在 MTC 面板显示记录器状态和最近阶段的计划、实际秒数。悬停查看批次、任务目录和异常。记录器状态话题为 `/diagnostic_recorder/status`。关闭记录有独立提示，心跳超过 3 秒未到显示离线。

JSONL 随事件追加。任务开始、规划最终报告、执行阶段结束和任务终态触发摘要刷新，其他变化约每秒汇总。无需退出程序。记录进程意外退出后，存活的启动器会尝试重新选出记录进程，另开批次并在 metadata 的 recovery 中标注上批次及时间。中断区间无法补录，前一批未完成的任务标为 interrupted。最新任务、最近成功和最近失败或取消可分别从 `logs/latest_task`、`logs/latest_success`、`logs/latest_failure` 进入。

- `metadata.json` 记录 Git 分支、提交、排除日志与构建产物后的工作区状态，以及可找到的关键二进制和启动配置的 SHA-256、路径与修改时间。源码提交不能单独证明车上已重建。
- `health.jsonl` 记录 YOLO 彩色图输入和 ICP 点云、检测与配准速率、年龄及 TF 失败计数。点云反映深度链路输出，不单独订阅原始深度图。`icp.jsonl` 中 raw_poses、frame_slots、fused_slots 对应基座系观测、当帧槽位、窗口融合。raw_index 指向当帧原始位姿数组。
- `execution.jsonl` 来自 `/engineer_mtc/execution_diagnostics`，每个阶段一条。任务摘要中 total_s 从首次任务状态至首次终态，first_send_s 和 third_extraction_s 也从首次状态开始。manual_wait_s、storage_wait_s、阶段 gap_s 可能重叠。阶段计时为单调时钟，跨阶段时间使用 ROS 时间。子轨迹只记录计划时长。控制器 tracking 按时间窗和关节名匹配，缺少反馈时指标为空。peak_velocity 为反馈值，position_delta_peak_per_s 为位置差分估计，可能受采样抖动影响。
- `serial_rate.jsonl` 根据硬件计数器差分估计收发频率。handoffs 依据观察到的 PICK_DONE 和 STORE_DONE 配对，缺失边沿时不推算。

从 `logs/latest/summary.json` 开始复盘。先看任务数、各结果数量、失败阶段、视觉性能、候选均值和 dropped_events。任务索引中的目录名按接收顺序递增，不等同于 MTC 的 task_id。失败阶段来自终态之前最近一次任务状态，只说明在哪个阶段退出，具体原因要结合消息核对。未收到终态就结束记录的任务标为 interrupted。记录器异常断电时最后的摘要可能滞后，优先核对 JSONL 末尾。

| 文件 | 复盘用途 |
|---|---|
| metadata.json | 主机、时间、Git 分支与提交、工作区是否有改动、启动配置路径和覆盖项、硬件模拟标志 |
| parameters.yaml、parameters.jsonl、parameters_changed.jsonl | 取矿、视觉等节点的最新参数、历次快照和变更事件。串口插件记录启动使用的硬件 YAML。跳过大型机器人描述和 OMPL 插件配置。未上线或参数服务未返回的节点可能缺失 |
| warnings.jsonl、detections.jsonl | 批次内相关 ROS 节点 WARN 及以上消息、降频的检测框。按 received_ns 对齐事件 |
| task_*/summary.json、status.jsonl | 任务摘要、阶段切换与采样进度，包含原始 task_id 和 vision_token |
| task_*/icp.jsonl、layout.jsonl、poses.jsonl | 每帧点数、配准、耗时、验收原因、布局和实测标记，单矿或兑矿按实际收到的位姿记录 |
| task_*/planning.jsonl | 每次规划诊断更新。by_direction 逐角度统计搜索和各阶段通过数量，同一 pick_index 和 plan_attempt 的计数是累计值，优先取 final_report。planning_source 为 0 前台、1 后台、2 重算 |
| task_*/queue.jsonl | 三矿队列状态、交接等待、命中与失效原因。按任务和视觉 token 与前台状态对齐 |
| task_*/candidates_N_A.json | 第 N 次取矿、第 A 次规划尝试的终态候选。旧记录为 candidates_N.json。关闭 pick.record_candidate_details 后仅保留选中解指标和统计。单矿 N 为 0。用 target_id 对照真实矿位。selected 标记当前选优结果，最终执行状态看 status。预抓取关节累计行程单位 rad，TCP 长度单位 m，最大直线段步长单位度 |
| task_*/hardware.jsonl、storage.jsonl、joints.jsonl | 硬件状态变化、存矿请求和执行或等待存矿期间约 10 Hz 的关节状态。按 name 对齐，不能假设数组顺序与规划组相同。模拟反馈不代表实际关节运动 |

只在收到相应数据时创建明细文件。JSONL 每行包含 received_ns（本机接收时间，Unix 纳秒）和 data（消息内容），非有限浮点数写成 null。YOLO 框号在同一轮锁框内使用，不能当成布局矿位跨任务比较。默认不保存原始图像、点云、完整轨迹点。文件写入独立于 ROS 控制回调，队列满时丢失的事件在 dropped_events 中计数。

[记录配置](ros2_ws/src/diagnostic_recorder/config/diagnostic_recorder.yaml) 可由两种启动模式的 JSON 覆盖。把以下对象合并到已有的 parameters 中，两端使用相同设置。共享批次采用取得记录锁的启动器配置。

```json
"diagnostic_recorder": {
  "enabled": true,
  "record_joint_states": true,
  "joint_sample_hz": 10.0,
  "record_warnings": true,
  "max_storage_mb": 500
}
```

超过 500 MB 时按时间从旧到新清理记录器创建的历史批次。运行中的批次及最新一批保留，单次长测可能暂时超过限额。需要长期保存的记录请移出 logs。该限制只管理诊断记录，不涉及独立录像或 ROS 自身的日志。若没有生成记录，检查 `.cache/diagnostic_6.log`（6 为默认 ROS 域）及是否已构建 diagnostic_recorder。
