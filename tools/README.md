# Engineer_27 工具索引

以下命令从项目根目录执行。日常运行仍使用 `./run.sh`，远程面板使用 `./run_rviz.sh`。

| 目录 | 用途 | 硬件与文件影响 |
|---|---|---|
| [internal](internal/) | 启动配置解析和 ROS 通信域设置 | 正式入口依赖，解析器会生成启动配置 |
| [systemd](systemd/) | Jetson 自启动与服务管理 | 启动或重启可能连接真机，取决于 `config/1.json` |
| [preview](preview/) | 机械臂 URDF、关节滑块和相机安装预览 | 仅本地模型和 TF，不连接相机或机械臂 |
| [model](model/) | 矿物几何生成、兑矿推理权重转换 | 离线写入资源文件 |
| [tests](tests/) | 启动、视觉、串口、诊断和任务集成测试 | 使用替身进程、虚拟串口或模拟硬件 |
| [benchmark](benchmark/README.md) | 多矿离线规划与耗时对比 | 不执行轨迹，默认输出到 `.cache/benchmark/` |

## 启动与部署

`source tools/internal/ros_env.sh` 让当前终端使用项目通信域。`run.sh` 调用 `internal/read_startup_config.py` 合并 JSON 和包内配置。

`./tools/systemd/manage.sh preview` 预览服务文件。`install` 安装并启用开机启动，`restart` 立即重启或启动服务。详见[项目说明](../README.md)。

## 模型预览和准备

- `./tools/preview/robot.sh` 默认打开 `assets/engineer/arm.urdf`。可用 `urdf:=文件路径` 或 `rviz_config:=文件路径` 切换模型或[预览配置](preview/rviz/)。
- `./tools/preview/camera.sh` 预览 D435 安装位置和坐标系。
- `python3 tools/model/build_energy_model.py --energy-dir 目录` 从该目录读取 `energy.stl`，写入或覆盖 `energy.urdf` 和 `collision_report.json`。省略目录时使用 `assets/energy/`。
- `python3 tools/model/prepare_pose_checkpoint.py 源权重 新权重` 仅用于可信的兑矿训练权重。输出文件须不存在，依赖见[脚本说明](model/prepare_pose_checkpoint.py)。

## 测试与回放

构建后在单独终端运行。测试使用未占用的本机 ROS 域，避免与运行中的机器人共用话题。

```bash
source ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=88
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tools/tests tools/benchmark/test_replay.py
python3 tools/tests/multi_pick_smoke.py serial_start
```

`multi_pick_smoke.py --help` 列出独立集成场景。各 ROS 包的 C++ 测试仍在各自的 `test/` 下，由包内 CMake 注册。

`./tools/benchmark/run.sh --experiment current --repeat 1` 使用当前代码做一次离线三矿规划。固定输入和历史基准见 [data](benchmark/data/)，历史报告与 CSV 见 [reports](benchmark/reports/)。不带实验参数时默认运行历史 B00 对照。
