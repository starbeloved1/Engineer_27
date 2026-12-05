# Engineer_27 协作约定

最后更新：2026-12-05。

## 当前目标与功能状态

本项目面向 RoboMaster 2027 赛季重装机器人的工程业务，主要功能是**取矿和兑矿**。“矿”正式称能量单元；“兑矿”指将能量单元装配入科技核心。不要当作英雄自瞄项目。

以下以用户于 2026-12-02 说明的状态为基线，并随本次实现更新；验证范围见下文：

| 功能 | 当前状态 | 工作安排 |
| --- | --- | --- |
| 视觉取单个矿 | 已完成 | 保留已有能力，修改共享模块时注意兼容 |
| 放矿／存矿 | 已有代码，独立入口与结构已重构；实机仍未验证 | 本轮按用户授权解耦，不扩展动作或宣称实机可用 |
| 视觉取多个矿 | TODO，后续一定会做 | 保留为明确待办，当前不主动扩展实现 |
| 兑矿／能量单元装配 | 视觉定位第一版已实现并离线验证；装配动作未实现 | 当前开发主线，继续验证定位与实现装配，不能标记为兑矿已完成 |

- “已有代码”“可用”“验证通过”必须区分。README、服务入口或预留模式不能证明功能可用。
- 单矿视觉取矿已完成是用户确认的项目进展，不代表本次会话已重新进行实机验证，也不等于完整取兑系统完成。
- 不将放矿作为兑矿开发的前置条件，不因已有放矿代码而主动修复或扩展。兑矿子任务可按需要明确“能量单元已夹持”等输入条件。
- 多矿视觉取矿是确定的后续任务，但现有数组输出、`target_index` 或检测多个框不能视为已实现多矿连续取矿与稳定身份管理。

## 交流与持续维护

- 默认使用中文。讨论功能时先说明对象、动作、输入输出和模块职责，再解释技术实现；从已有机械臂规划知识和可运行的小实验衔接视觉概念。
- 运算平台：用户于 2026-12-02 说明使用 Jetson Nano；具体为原版 Nano 还是 Orin Nano、内存及 JetPack／CUDA／TensorRT 版本尚待确认，部署前核对，不能默认套用较新 Orin 的环境。
- **随工作进展同步更新本文件**：用户确认功能状态、调整优先级或作出技术决策，以及实现改变入口、接口或模块职责时，在同一任务中更新相关条目与日期，不等用户再次提醒。
- 更新时区分用户确认、代码已有、离线验证与实机验证；未做的验证如实记录，不能凭代码合入就宣称完成。
- 本文件保存当前约定和状态，详细使用方法放 README 或对应模块文档，避免堆积会话流水账和重复内容。
- 用户提供的上层工作区约定仍适用；其中早期“仅离线实验”等实现状态与本文件冲突时，以本文件中的最新状态为准。不要把旧硬件准备情况当作当前事实；上层说明文件是否存在应以实际目录为准。

## 当前代码阅读入口

以下均为相对本仓库根目录的路径，修改前结合源码核对，不沿用旧目录假设：

- `README.md`：总启动、集中配置、RViz 任务控制和辅助工具。
- `build.sh`、`run.sh`、`config/1.json`：构建入口、总启动入口和启动配置；包内 YAML 保存算法、规划与硬件参数。
- `ros2_ws/src/vision_nodes/README.md`：现有单矿取矿视觉链路，D435 图像／点云 → YOLO 或手动 ROI → 点云过滤与 ICP → 矿位姿输出。
- `ros2_ws/src/camera_driver/`：用户于 2026-12-02 要求独立出的共享相机／录像分组，与 `vision_nodes/`、`pose_solver/` 并列。内部保留 `camera_driver` 和 `video_recorder` 两个 ROS 包，分别位于同名子目录，分组本身不是包。两条视觉流程共用相机图像、内参、相机 TF 与录像，不复制相机驱动。
- `ros2_ws/src/vision_nodes/`：取矿检测、模型点云、配准和公共视觉库的功能分组目录，相机／录像已移至并列的 `camera_driver/` 分组。各子包职责以源码和配置为准。
- 相机共享配置现位于 `ros2_ws/src/camera_driver/camera_driver/config/camera.yaml`。迁移不改变包名、节点名、话题、图像参数和录像行为，`camera_config` 与 JSON 录像参数覆盖仍沿用现有入口。
- 用户于 2026-12-02 要求录像改为旁路：`run.sh` 中 `video_recorder` 只加入统一清理列表，不加入核心退出监测列表。录像正常／异常退出不停止主链路；核心 launch 退出、Ctrl+C 或总入口退出时仍统一关闭录像。适用于取矿、兑矿和比赛组合；仅启动录像时随其自身结束。录像 launch 的 Shutdown 仅结束自身旁路 launch，不触发核心停机。
- 旁路验证：录像包构建通过；18 项隔离替身进程测试通过，覆盖录像退出码 0／7／SIGKILL、各模式核心故障、Ctrl+C 统一退出及仅录像运行；未启动真实相机、串口或机械臂。回归入口为 `tools/internal/tests/test_run_supervision.py`。
- 2026-12-02 相机分组迁移验证：两个包构建通过，迁移的 13 个源码／配置文件哈希一致；两条视觉流程配置合并、安装资源与启动参数解析通过；合成 RGB 图像录制并回读 12 帧 MP4，验证新位置的录像目录解析、30 FPS 配置读取、尺寸及通道转换。未启动真实相机、串口或机械臂，不替代车测。
- `ros2_ws/src/pose_solver/`：用户于 2026-12-02 确定的兑矿视觉功能分组，与 `vision_nodes/` 并列，本身不是包。`pose_detector` 保持 Python，做 YOLO 关键点检测；`pnp_solver` 按用户要求改为 C++，做关键点滤波、配对、PnP、质量输出和包内 TF。用户明确暂不独立划分 `pose_transform` 包。
- `ros2_ws/src/engineer_msg/`：2026-12-03 按用户要求将原视觉接口包改为项目统一消息包，并迁入 MTC 的 `PickStatus` 和串口的 `HardwareStatus`。共 7 个消息：`PickStatus`、`HardwareStatus`、`Keypoint2D`、`PoseDetection`、`PoseDetectionArray`、`CorePose`、`CorePoseArray`。其他包不再保存或生成自定义 `.msg`；新增自定义消息统一放在本包，避免接口包反向依赖算法或业务包。
- 消息集中迁移保持字段、常量与话题名，ROS 类型前缀统一为 `engineer_msg/msg/...`；Python import、C++ include／命名空间、包依赖及构建均使用新名称。外部订阅者需要同步更新类型并重编，不能混用迁移前后的生成产物。
- 2026-12-03 消息迁移验证：受影响的 7 个包构建通过；7 种消息字段／常量核对、序列化与 Python → C++ → Python 收发通过；新类型的关键点 → C++ PnP → CorePoseArray／PoseArray 通路通过，包含三帧预热、原始时间戳和米制位姿。旧接口包及串口／MTC 的旧消息生成产物已移出活动工作区。未启动真实硬件或机械臂。
- 当前全量构建发现独立问题：取矿 `yolo_detector` 的安装配置和默认参数仍引用 `model/best1.pt`，该文件当前不存在；本次消息迁移未修改模型选择。受影响包可用 `./build.sh --packages-up-to engineer_mtc sim_controller serial_driver pose_detector pnp_solver` 构建。
- `ros2_ws/src/engineer_mtc/`：MTC 任务与服务；当前包内 README 已被外部清空，阅读以源码为准。`src/pick/` 是取矿，`src/place/` 是尚未完成实机验证的存矿代码，`src/node/` 为公共业务入口和执行，`src/shared/` 为共享实现。
- 2026-12-05 MTC 已完成节点职责拆分及 pick/place 任务解耦，仍保持一个 `/engineer_mtc` 业务节点。`MtcNode` 管公共配置、ROS 注册和生命周期；`TargetProcessor` 管目标；公共 `TaskPlanner` 管接入／取消／提交／重播；`TaskExecutor` 管通用 Action 执行；`MtcFeedback` 管发布。pick/place 各自保留 `planner.hpp/.cpp`、`task.hpp/.cpp`、`execution.hpp/.cpp` 三组文件：planner 负责入口检查、目标准备、规划和选解；task 组装 MTC Task，阶段 1～3 构建函数保留为 task.cpp 内的辅助函数；execution 负责场景确认及结束处理；正常碰撞许可由 task.cpp 的阶段节点管理。
- 用户确认 place 独立于 pick 历史：移除 `extracted_` 前置条件，入口读取指定矿到配置末端的有效场景附着变换，并保留新鲜关节、槽位、任务互斥和停止未确认等检查。外部建立的正确附着物也可用于该入口；不自动创建或推断附着物。此调整不等于存矿已通过实机验证。
- 阶段合并与规划拆分仅调整文件组织，阶段函数体、规划选解和碰撞规则保持原样，不新增碰撞模块。工作区的 MTC tests 目录和模块 README 内容已被外部删除／清空，本次保持这些状态，并清理失效的 CMake 测试注册与测试依赖；前述 24 项测试为上轮历史验证，不视为本次重新运行。上次合并后 12 个函数体经忽略空白和注释的源码对照一致、构建通过；随后按用户要求将 planner 单独拆回，阶段函数仍位于 task.cpp，不调整碰撞规则；本次拆分后 12 个函数体和规划类声明对照一致，execution 与共享碰撞文件未改，engineer_mtc 构建通过。未进行实机验证。
- 按用户要求移除 `PlanningContext` 依赖中转。pick/place 的 planner 明确持有节点、共享状态、反馈、目标处理器和公共 TaskPlanner 的引用；公共求解、活动规划登记／取消、候选序列化、阶段解整理及预览拼接集中在 TaskPlanner。轨迹限位校验归 TaskExecutor 的公共静态方法，规划与执行共用。删除 planning_context.hpp/.cpp 和 execution_plan.cpp，保留 execution_plan.hpp 中全部计划数据结构及字段。此次仅调整公共功能归属，当时碰撞矩阵清理／保留及放行／恢复行为未变，后续统一见下条。构建通过；19 个函数体经依赖与调用路由归一化后与迁移前一致，ExecutionPlan 全部数据类型与字段保持原样。独立 ROS 进程接口检查通过，覆盖 7 个服务、新任务类型消息、place 实时附着检查和取消时任务身份保留；未进行实机验证。
- 2026-12-05 按用户要求统一正常碰撞规则到阶段内：pick/place 的 task.cpp 每个业务阶段自行放行、运动、恢复，存矿阶段保留槽内矿与车体的必要接触许可。任务 execution 不再写碰撞矩阵；公共 TaskPlanner 不再剥离阶段解的 ACM，删除 keep_solution_acm 分支，正常执行直接应用所选解的场景更新。共享 collisionUpdate 只提供支持双向传播的许可节点，不引入端点碰撞检查，运动仍由原求解器检查；具体接触对仍由任务定义。公共 TaskExecutor 执行前读取实际 ACM，仅在失败／取消且停止已确认后回滚，停止未确认或恢复失败则阻止后续任务。原运动调用、参数、许可范围、规划选解和模式门控不变。
- 本轮碰撞统一验证：engineer_mtc 构建通过；临时目录中的 12 项 C++ 离线检查通过，覆盖阶段解保留许可、空／机器人默认项矩阵恢复、Connect 双向传播与跨阶段监控、真实任务工厂阶段边界、自动／分步、失败／取消回滚、停止未确认和恢复失败。独立 ROS 进程的 7 个服务与 place 附着入口检查通过；运动原语调用与参数经源码对照一致。临时检查未恢复被外部删除的 tests；未进行真实控制器、完整机器人规划执行或实机验证。
- 2026-12-05 参数归属已整理，本轮不实现 exchange：`engineer_mtc.yaml` 使用 `robot`（规划组／参考系／TCP 标定）、`scene`（矿 ID／URDF）、`execution`（模式／反馈时效）、`pick`、`place` 命名空间。公共配置由节点读取；pick/place 的 planner.cpp 各自声明、校验并读取本业务动作参数，每次规划得到独立 Settings 值，再传给 task.cpp。启动时也调用同一读取函数校验配置；输入订阅／连续取样参数由 pick planner 读取后传入 TargetProcessor，随节点启动固定。机器人与场景资源同样随启动固定，已有计划不随参数修改而改变。
- 原 shared/task_settings.hpp 已删除；shared/motion_settings.hpp 只定义 RobotSettings、MotionSettings。业务 Settings 分别放在 pick/task.hpp、place/task.hpp；shared 不读取业务参数，不保存拔矿／存矿等字段。node/parameters.hpp 提供 ROS 参数读取、校验及按业务前缀读取通用运动配置的辅助函数。contactIK 明确接收候选数，不再通过 bool pick 识别业务；IK 候选数与 OMPL planning_attempts 分开。共享场景资源提供固定 objectId，存矿执行策略保存所选计划的 stored ID。
- YAML 原有 36 个参数值已按新归属迁移，原公共运动参数分别填入 pick/place，之后可独立调整；六个阶段的运动与碰撞逻辑未变。模拟 pick_demo.yaml、config/1.json 和根 README 同步迁移；JSON 参数覆盖递归校验、合并分组，保留未覆盖字段。旧扁平 MTC 参数覆盖在启动时明确报错，需改成分组键；ROS CLI 使用点号名，如 pick.pregrasp_distance、execution.mode。
- 本轮参数整理验证：engineer_mtc 构建通过；18 项临时 C++ 离线检查通过（含上轮碰撞／执行回归，以及参数隔离、快照、原默认值与真实 YAML、非法值校验、显式 IK 上限），9 个启动配置场景通过。36 项原 YAML 数值对照与 6 个阶段函数体经参数引用归一化后对照一致；独立 ROS 节点验证默认＋演示 YAML 的参数叠加、7 个服务与 place 附着检查。未恢复已删除的包内 tests 或空 README，未启动真实硬件，未进行完整机器人规划执行或实机验证。
- 当前计划 `ExecutionPlan` 拥有任务类型、有序阶段列表、执行策略、预览和选中 MTC Task；阶段按构建时登记的 creator 对象提取，取消名称解析、六格数组与全局阶段范围。任务解的使用期覆盖执行／分步等待，替换前等待旧工作线程退出。
- 用户选择统一任务内编号：pick/place 都是阶段 1～3，阶段构建函数已合入各自的 task.cpp。`engineer_msg/PickStatus` 新增 `task_type`（NONE=0、PICK=1、PLACE=2），保留消息和话题名；`pick_stage` 也按任务内编号发布。消费者必须同步重编和重启。RViz 显示任务类型，不再用缓存附着状态硬性禁用存矿规划按钮；后端实时检查并回写附着状态。
- 本轮保留原运动阶段、规划预算与选解算法、模式 2 门控、轨迹范围、取消／超时预算、夹爪到位检查的停用状态；正常碰撞许可现按上述约定统一到阶段，异常恢复集中在公共执行器。不引入 exchange、模式 3 或任务自动串联。此前只拆分类的 21 函数／19 组 ROS 对照是上一轮验证记录，本轮以新增任务回归结果为准。
- 上一轮任务解耦验证（历史）：消息、MTC、串口依赖和 RViz 面板构建通过；新增 24 项 C++ 离线回归通过（阶段对象匹配与差分场景、外部附着矿的存矿入口、自动／分步、取消、控制权变化、Action 拒绝／失败、超时未确认、确认重试及碰撞恢复失败）。独立 ROS 进程验证全部 7 个服务、新任务类型消息的 C++→Python 收发、实时 place 附着拒绝和取消时任务身份保留。六个运动阶段经编号／命名空间归一化后与迁移前一致，共享算法、配置和 launch 未改；尚未验证真实控制器或完整运动规划执行，未运行实机。
- `ros2_ws/src/serial_driver/`：硬件、串口协议及模拟硬件；`mock_mode: 3` 目前是兑矿预留，不能视为已有兑矿流程。
- `ros2_ws/src/moveit_config/`、`ros2_ws/src/sim_controller/`：MoveIt 配置、模拟和 RViz 控制相关实现。
- `assets/engineer/arm.urdf` 与 `assets/engineer/meshes/`：当前机器人模型；`assets/energy/`：矿模型；`assets/source/`：原始资料归档，不随意覆盖或重生成。
- 旧工作区说明中提到的 `act_interfaces/action/PlanMotion.action`、旧 `assets/arm.urdf` 和早期实验／文档路径不代表当前仓库仍存在；使用前先查找，不以旧说明替代当前接口。

## 兑矿开发约定

- 取矿识别能量单元，兑矿定位科技核心并完成装配动作；不要直接将现有矿检测输出当作科技核心位姿。
- 既有方向是先参考北理单目关键点 + PnP 兑矿方案的功能与算法链路，按本项目习惯组织代码；这是此前确认的方向，不能据此声称已实现。若用户调整方案，及时更新本文件。
- 兑矿模型：用户于 2026-12-02 确定使用港科 `RM26_engineer_exchange_model/yolopose/v11.02/best.pt`，后自行移至 `model/pose.pt`。模型元数据保存在 `model/HKUST_openvino_metadata.yaml`，不再使用旧 `model/exchange/` 路径。用户同时调整了取矿模型文件，不擅自还原或改写其改动。
- 原 `pose.pt` 含 NumPy 2／Albumentations 训练状态，当前 NumPy 1 环境直接加载失败。已保留原件，新增 `tools/prepare_pose_checkpoint.py` 离线生成 `model/pose_inference.pt`，清除训练元数据，541 个网络参数／buffer 与原件逐项一致；定位包默认安装和加载推理副本，运行时保持 NumPy 1.26.4。准备环境与推理环境分开，不能通过升级 ROS 环境到 NumPy 2 规避问题。
- 兑矿视觉拆包后：`pose_detector` 发布 `/pose_solver/detections`（`PoseDetectionArray`）；`pnp_solver` 发布相机光学系 `/pose_solver/core_observations_camera` 和转换后 `/pose_solver/core_observations`（均为 `CorePoseArray`）。转换目标系默认 `camera_link`，可配置 `base_link` 或留空保持光学系。核心自身原点位姿为 m／单位四元数，保留采集时间。TF 缺失时相机结果保留、转换结果无效，不使用其他时刻 TF 回退。
- `/pose_solver/core_poses` 保留为只包含转换后有效目标的 `PoseArray`。正式任务优先使用包含候选有效性与质量的 `CorePoseArray`。漏检、解算失败、时间戳／内参异常、TF 失败和断流均显式标记无效／清空有效位姿，不刷新旧观测时间。候选序号仅为逐帧关联，不保证跨帧身份。暂未对接 MTC 或装配动作。
- 当前核心几何参考北理配置（见 `ros2_ws/src/pose_solver/pnp_solver/config/core_points.yaml`），未加入北理 IMU、固定相机平移和执行目标偏移，实物几何及相机外参仍须核对。
- 2026-12-02 用户确定：detector 暂用 Python，PnP 使用 C++，算法先按北理开源移植，组织习惯对齐本项目。`pnp_solver` 为 `ament_cmake` 包，采用 `include/pnp_solver/`、`src/main.cpp`、`src/pnp_solver_node.cpp` 与独立滤波／配对／解算实现，配置和 launch 保留原入口；不照搬北理目录或新增 TF 包。
- 当前 PnP 算法与北理 `6c45a0d` 对齐：逐关键点三帧均值、原双目标配对、SQPnP RANSAC（3000 次、3.5 px、0.99）及内点 LM 精修。关键点按 score > 0 参与，ring 仅参与滤波不参与 PnP；移除先前自行加入的 IPPE 分支及内点比例／最大 RMSE／距离门限。RMSE 作为观测质量输出，不能当成实测精度或额外拒绝阈值。
- C++ 适配保持现有 CameraInfo、消息及采集时刻 TF；输入异常、无目标、断流和相机内参／坐标系变化时重置滤波窗口，恢复后重新预热。候选 0 为本帧右侧、1 为左侧，单目标为 0；不提供跨帧追踪。可见位图沿用本项目模型 12 点顺序，不照抄北理串口的紧凑 11 位布局。
- 活动包不再依赖 Python PnP。迁移时旧源码与旧构建／安装目录曾备份到 `.cache/pnp_cpp_migration_previous/`；本次验证期间 `.cache/` 已被外部清理，不能再假定备份、验证脚本或实验环境存在。用户删除的旧测试文件保持删除。
- 2026-12-02 C++ 迁移验证：两包及消息包构建通过；与北理源码对照的 12 帧滤波、66 种配对和 8 组 PnP 输入通过，在本机 OpenCV 4.5.4 下 PnP 数值一致。10 组 ROS 检查覆盖三帧预热、六自由度、毫米转米、朝向与 TF 变换、时间戳、非法输入、断流、内参变化及缺失／错误时刻 TF。真实 CPU 模型联跑通过空白帧同帧通路；参考样图的输入间隔触发断流，未完成三帧有效位姿联跑验证。未启动真实相机、串口、机械臂或验证 Jetson 性能。
- 2026-12-03 按用户要求移除两个视觉包的 `third_party/` 目录及对应安装项；模型元数据移至根目录 `model/HKUST_openvino_metadata.yaml`，随检测权重一起安装到 `share/pose_detector/model/`。不改算法依赖和运行接口。
- 新增启动入口 `./run.sh --config config/pose.json`，支持 `pose_config`／`pose_python` 和节点参数覆盖；`debug:true mode:pose` 只启动视觉，`debug:false` 仍沿用既有取矿组合。
- 拆包前的 `exchange_pose_solver` 合包不再作为活动包或启动入口；旧备份目录 `.cache/pose_solver_refactor_previous/` 已随缓存清理，不假定仍存在。模型文件及用户原有改动保留。
- 2026-12-02 拆包验证：`./build.sh --packages-up-to pose_detector pnp_solver camera_driver video_recorder` 构建通过；检测包 4 项、PnP 包 17 项测试通过，包含消息序列化、合成六自由度恢复、畸变、离群点、配对、TF 位置／朝向变换、缺失 TF、禁止用其他时刻 TF 替代、断流和异常输入。两个独立进程使用真实 CPU 权重和相机话题验证：空白图输出空结果，港科参考叠图检出两类特征、输出一个核心，外部消息、包内 TF 和同帧 JPEG 通路通过。该实验使用合成内参与 TF，不证明 Jetson 性能、相机实拍精度或装配已完成；未启动真机、串口或运动控制。
- 本机离线 CPU 验证曾使用 `.cache/pose_solver_venv`（NumPy 1.26.4、Ultralytics 8.4.211、CPU torch），该环境已随缓存清理，使用前需重新确认环境；它不作为 Jetson 的依赖版本模板。Jetson 仍需按实际型号与 JetPack 准备 CUDA 推理环境。
- 不照抄参考仓库的包布局，不因取矿使用 ICP 就默认兑矿也必须使用 ICP；具体新增模块、语言和接口结合当前需求确定。
- 对每个子任务明确视觉输入、目标几何、对象原点、轴方向、单位、时间戳、有效／失效语义，以及交给规划或控制层的输出。
- 当前规划末端配置为 `link_6`；抓取几何另有 `object_to_tcp_*` 和 `tip_to_tcp_*` 变换。物体位姿、TCP 位姿与规划末端位姿要分别处理，配置偏移不能自动视为实物标定结果。
- 视觉定位成功、机械臂执行完成、裁判判定装配成功是不同事件。兑矿涉及插入、平移和绕机构轴旋转时，必须考虑对应接触路径；普通末端到位规划不证明完成装配。
- 需要双目标时明确目标身份与关联，不能长期仅按画面左右或数组索引区分科技核心。

## 修改范围与验证

- 2026-12-02 用户确定后续在 `main` 分支开发。已将本地及远程 `main` 快进至车上验证的 `jetson` 提交 `f119554645e1a4793d88cb986d7da0778a836137`，并创建、推送附注标签 `jetson：视觉稳定取单个矿`。该标签仅标记该稳定提交，不包含当前未提交的兑矿开发；不随意移动已发布标签。
- 操作前检查本仓库 Git 状态，保留用户已有改动；不擅自清理、还原、提交或推送。
- 新功能在本仓库实现。父目录其他参考仓库默认只读，不跨仓库批量修改；模型、权重和数据遵循来源许可。
- 规则资料位于父目录 `../docs/`；规则事实以对应版本手册正文、表格、图示和附注为准，引用印刷页码。2026 实现及通信文档不能证明 2027 规则或接口兼容，涉及规则时先核对适用版本。
- 修改共享视觉、规划、执行和配置时，保留已完成的单矿取矿行为，说明对现有链路的影响。
- ROS／MoveIt 使用系统 Humble 环境，检测 Python 环境按当前包说明配置，不混合多个参考仓库的环境。
- 验证按改动范围执行：文档修改检查事实、路径和差异；代码修改执行对应构建与必要测试，并说明验证范围和未验证项。
- 不为验证文档而启动真机、串口或部署脚本。启动调试前核对实际配置：`debug: false` 会跳过 JSON 参数覆盖并使用包内配置，不能仅凭 JSON 的模拟硬件开关判断运行模式。
