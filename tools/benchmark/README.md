# 多矿离线规划基准

在 Engineer_27 根目录运行。复用当前构建的 MTC、IK、OMPL 和时间参数化。工具不会启动视觉、move_group、控制器或串口，也不发运动请求。无需运行项目根目录的 run.sh。使用本机 ROS 域 91。

## 正式代码复验

正式任务和 current 回放只使用 robot.velocity_scaling、robot.acceleration_scaling，默认均为 1.0。B04 的分段设置仅用于离线复现实验。

```bash
./tools/benchmark/run.sh --experiment current --repeat 30
./tools/benchmark/run.sh --experiment current --profile main --repeat 30
```

第一条保留 21:28 的起点、顺序和现场抓取姿态（绕 X 旋转 π），使用已安装的模型和当前取矿时序。第二条将规划配置切到工作区 YAML，仍保留冻结布局、顺序和交接起点。两种回放都对比候选时间与实际组装的执行阶段。下文 B00～B04 是历史对照，默认覆盖为 1/1 模型上限。B00、B01 还恢复旧的连续夹爪计时。回放不会控制硬件。

以下是六轴上限 2/2 时的历史复验数据，布局为 21:28，顺序为 2→4→5。当前模型已改为 2/4，复现下表需用 B04 离线实验同时恢复 2/2 上限和旧三段速度比例 0.85/0.50/0.75。时间为三矿计划动作秒数，包含三次闭爪，不含视觉、规划等待、下位机存矿回零与控制器开销。

| 规划参数 | 成功 | 中位数 | P95 | 加速度采样峰值 rad/s² |
|---|---:|---:|---:|---:|
| recorded，保留现场绕 X 翻转 π | 30/30 | 11.3911 | 11.3912 | 2.307 |
| main，使用工作区抓取姿态 | 30/30 | 10.6908 | 10.6909 | 2.016 |

现场和工作区的抓取姿态不同，比较原始 B00 应使用 recorded。两组均未做实车验证。

## 启动

已构建时直接执行第一条。换机器或改过 C++ 后先执行第二条重建。

```bash
./tools/benchmark/run.sh
./build.sh -j4 --packages-up-to engineer_mtc moveit_config
```

默认使用 [2128.json](data/2128.json)，来自历史提交 5843601 的 logs/20261215_212801_460399/task_001。取同一 vision_token 首个有效的 base_link 六矿布局，实测槽 1、2、4、5，顺序 2→4→5。首矿的规划起点用最早执行关节采样近似。后两矿沿用现场约定的六轴零位、夹爪开度 0.01 m、速度为零。冻结的现场参数包括速度与加速度缩放 1.0、抓取姿态绕 X 翻转 π。使用当前机器人模型、空规划场景及当前目标矿，未重建现场其他障碍物。

按当前代码重新求解，IK 和 OMPL 有随机性。默认一轮，建议每项重复至少 10 轮。下列命令分别用于复测基线、暂改单个参数和对比当前工作区 YAML。每次都从相同的现场参数开始，单项覆盖不修改项目配置。最后一条会同时改变多个参数，仅用于核对配置。

```bash
./tools/benchmark/run.sh --repeat 10 --compare tools/benchmark/data/baseline-2128.json
./tools/benchmark/run.sh --repeat 10 --set pick.pregrasp_distance=0.11 --compare tools/benchmark/data/baseline-2128.json
./tools/benchmark/run.sh --profile main --compare tools/benchmark/data/baseline-2128.json
```

可用 `--out .cache/benchmark/实验名` 指定新目录，不覆盖已有数据。`--compare` 也接受上次的结果目录。比较前检查冻结输入，打印不同设置并把差值写到 summary.json。模型变化会提示。若要从其他实车任务提取输入，使用 `--task logs/批次/task_001`，需要同批次 parameters.yaml 和任务内的 summary.json、layout.jsonl、joints.jsonl。也可用 `--input 路径/input.json` 固定输入。新场景先建立自己的基线。

## 结果

默认写到 .cache/benchmark 下的时间戳目录。首个成功轮按矿位展示，选中列为现有评分选中的计划时长，最短列仅供比较。候选列是选中编号与完整候选数。单位均为秒。

- `trials.csv` 每轮一行。`first_plan_s` 是首矿求解时间。`compute_s` 是三次串行求解之和，不含一次性模型初始化、在线快照或任务交接。实车后两矿有后台预规划，不应将 compute_s 直接叠加到运动时间。
- `motion_s` 是三矿选中轨迹最后时间戳的总和，含开爪、预抓取、接近、闭爪、拔离。`fastest_s` 是每颗在本轮已生成候选内用时最短者的合计，仅用于分析。两者均不含视觉、执行器等待、实际控制延迟或嵌软存矿。
- `candidates.csv` 每个完整候选一行，含原始评分和五段时长。TCP 路长和六关节累计角度只统计预抓取。程序对选中结果逐阶段校验时长。
- `summary.json` 含逐轮规划诊断、失败原因、候选、统计和可选的基准变化量（本次减基准）。`baseline.json` 是可跨工作区比较的精简结果。另存 input.json、settings.json、params.yaml、planner.log 及逐矿诊断中间文件。
- 每轮首次失败即结束该轮，后续轮继续。任一轮失败返回非零。统计只含成功轮，比较时先核对成功率。P95 使用最近秩，10 轮时等于最慢值。小样本和不同主机的规划时间不宜直接作性能结论。

## 实验记录

每次保留相同输入、明确唯一改动、相同重复数，记录基准、上一轮差值和失败率。算法修改后先构建，再用同一命令回放。未确认的改动不要叠入下一次实验。

| 实验 | 改动 | 成功 | 首矿求解中位 | 三矿求解中位 | 计划动作中位 | 动作 P95 | 候选最短合计中位 |
|---|---|---:|---:|---:|---:|---:|---:|
| [B00](data/baseline-2128.json) | 原评分，21:28 现场参数 | 10/10 | 0.394 | 2.476 | 21.114 | 21.292 | 18.888 |

B00 使用 main 3a227e7 加离线工具，构建指纹及逐轮时间见链接。不同单项的中位数不保证相加等于总量中位数。此处没有验证实车节省时间。

## P0 实验入口

默认 B00，保留原代价选优。参数 `--experiment` 选择逐项累加的方案。进入工程根目录执行。

```bash
./tools/benchmark/run.sh --experiment B01 --repeat 10 --compare tools/benchmark/data/baseline-2128.json
./tools/benchmark/run.sh --experiment B03 --repeat 10 --compare tools/benchmark/data/baseline-2128.json
./tools/benchmark/run.sh --experiment B04 --repeat 30 --compare tools/benchmark/data/baseline-2128.json
./tools/benchmark/run.sh --experiment B04 --set pick.approach_acceleration_scaling=0.8
```

- B01 以五段轨迹总时长选优，同纳秒时比较原代价。首矿提前收敛也使用时长。保留 cost 字段原有含义。正式单矿和多矿默认开启 `pick.time_priority`，历史 B00 关闭。
- B03 将 OPEN 与预抓取起点放在同一时刻，额外等待为零。到达抓取点发 CLOSE，0.300 秒后开始拔离。summary.json 中 switch_timeline 相对每颗矿起点，候选 raw_seconds 保留原始轨迹时间。正式执行已采用同样时序，实际夹紧时间待验证。
- B04 增加预抓取、接近、拔离、夹爪各自的缩放。参数为 `pick.<阶段>_<类型>_scaling`，阶段为 pregrasp、approach、extract、gripper，类型为 velocity、acceleration，范围 (0,1]。默认继承全局值。夹爪缩放只影响原始连续轨迹，离散开关模型仍按 0 和 0.300 秒计时。

详细结果见 [P0 实验记录](reports/P0.md)。

## P1 关节上限和阶段缩放

沿用 B04 的布局、开闭爪计时及时间选优。以下选项只改变独立回放进程，运行前重新编译 engineer_mtc。结果与解读见 [P1.md](reports/P1.md)。

```bash
./tools/benchmark/run.sh --experiment B04 --repeat 10 --velocity 1,1,2,2,1,1 --acceleration 2
./tools/benchmark/run.sh --experiment B04 --repeat 30 --velocity 2 --acceleration 2 \
  --stage-scale pregrasp=.85,1 --stage-scale approach=.5,.75 --stage-scale extract=.75,1
./tools/benchmark/run.sh sweep --jobs 4 --repeat 10 --out .cache/benchmark/my-grid
./tools/benchmark/run.sh sweep --verify --jobs 4 --repeat 30 --out .cache/benchmark/my-check
```

- 上限接受一个统一值或 J1 至 J6 的六个绝对值，单位 rad/s 和 rad/s²。current 省略时沿用已安装的模型。每个阶段按速度、加速度顺序指定两个 (0,1] 系数，覆盖该阶段继承值，不能同时用 --set 改阶段缩放。
- peaks.csv 逐轮、逐矿、逐阶段、逐关节记录加载的模型上限、缩放、有效上限、离散轨迹点的绝对峰值及累计角行程。峰值不含点间插值。summary.json 的 peaks 只统计整轮成功样本。最大占比按每个关节自己的有效上限计算，可能和最大绝对峰值来自不同关节。
- sweep 目录下的 results.csv 汇总各组中位数、P95、峰值和占比。新建目录防覆盖。批量回放使用本机 ROS 域 70 起，每个工作进程一个域。勿同时运行两批。并发时只比较计划动作时间，规划墙钟耗时受争用影响。

## P1-expanded 扩展速度与加速度范围

使用 P1 的 trim 方案。预抓取、接近、拔离的速度缩放依次为 0.85、0.50、0.75，加速度缩放均为 1。每次只修改回放进程的模型关节上限。完整结果见 [P1-expanded.md](reports/P1-expanded.md)。

```bash
./tools/benchmark/run.sh sweep --expanded --jobs 4 --repeat 10 --out .cache/benchmark/my-p1-expanded
./tools/benchmark/run.sh sweep --expanded --verify --jobs 3 --repeat 30 --out .cache/benchmark/my-p1-expanded-check
```

第一条遍历 42 组，第二条只复测速度和加速度上限为 (3,5)、(2,6)、(5,10) 的三组。

## P2 规划计算耗时（已停止）

保留历史串行回放入口 `./tools/benchmark/run.sh planning --only B11_5 --out .cache/benchmark/my-plan`。未采用这些搜索参数改动，未接入方向重排。[记录](reports/P2.md)
