#!/usr/bin/env bash
# 总启动只在这里组织：各功能包的 launch 自行读取所属 YAML。
set -eo pipefail
engineer_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<'HELP'
用法：./run.sh [--config FILE] [debug:=true|false] [mode:=mtc|vision|pose] [use_rviz:=true|false]
               [diagnostic_config:=FILE]
               [hardware_config:=FILE] [controller_config:=FILE] [sim_config:=FILE] [mtc_config:=FILE]
               [start_camera:=true|false] [start_detector:=true|false] [start_icp:=true|false] [start_bridge:=true|false]
               [camera_config:=FILE] [vision_config:=FILE] [foxglove_config:=FILE]
               [yolo_python:=FILE]
               [pose_config:=FILE] [pose_python:=FILE]
默认读取 config/1.json，命令行参数覆盖 JSON 中的同名配置。
debug=true 按配置选择模式和开关；debug=false 同时启动 MTC 和视觉流程，两种模式均应用 JSON 配置覆盖。
--config FILE 可选择其他 JSON；JSON 中的相对路径以该文件所在目录为基准。
parameters 中的节点参数始终合并到 .cache/startup 下的启动配置。
默认 mtc：启动硬件控制、MoveIt、engineer_mtc 和任务 RViz；启动不自动执行运动。
serial_driver/config/serial_driver.yaml 的 use_mock_hardware 选择模拟(true)/真实串口(false)。
机械臂 RViz 由 use_rviz 控制，未配置时读取 sim_controller/config/sim_controller.yaml。
vision：启动共享 D435／Bridge／录像，以及 vision_nodes 的 YOLO 和 PCL ICP；请先关闭 RealSense Viewer。
vision_pcl：保留为 vision 的兼容别名；各节点加载各自包内的 config。
pose：启动已有 D435、pose_detector、pnp_solver、Bridge 和录像，输出科技核心位姿，不启动运动控制。
      start_detector 控制检测与 PnP 两个节点；start_icp 在此模式不使用。
      debug=false 根据串口 mode 启停取矿或兑矿视觉；独立兑矿调试使用 debug=true mode=pose。
Foxglove 连接 ws://127.0.0.1:8765，查看视觉图像和点云。
各包 launch 独立加载默认 YAML，配置路径参数仅用于显式覆盖；Ctrl+C 统一退出。
录像为旁路进程，异常退出不停止主链路；主链路结束时仍统一关闭录像。
HELP
}

startup_config="$engineer_root/config/1.json"
command_arguments=()
while (( $# )); do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --config)
      if (( $# < 2 )) || [[ -z "$2" ]]; then
        echo '--config 需要指定 JSON 文件' >&2
        exit 2
      fi
      startup_config="$2"
      shift 2 ;;
    --config=*) startup_config="${1#*=}"; shift ;;
    *) command_arguments+=("$1"); shift ;;
  esac
done
if ! startup_arguments="$(/usr/bin/python3 "$engineer_root/tools/internal/read_startup_config.py" \
    "$startup_config" "${command_arguments[@]}")"; then
  exit 2
fi
startup_config="$(realpath -- "$startup_config")"
launch_arguments=()
if [[ -n "$startup_arguments" ]]; then
  mapfile -t launch_arguments <<< "$startup_arguments"
fi

debug=true
mode=mtc
controller_arguments=()
mtc_arguments=()
start_camera=true
start_detector=true
start_icp=true
start_bridge=true
camera_arguments=()
detector_arguments=()
model_arguments=()
icp_arguments=()
bridge_arguments=()
recorder_arguments=()
pose_arguments=()
pnp_arguments=()
for argument in "${launch_arguments[@]}"; do
  case "$argument" in
    -h|--help) usage; exit 0 ;;
    debug:=true|debug:=false) debug="${argument#*:=}" ;;
    mode:=vision|mode:=mtc|mode:=pose) mode="${argument#*:=}" ;;
    mode:=vision_pcl) mode=vision ;;
    use_rviz:=true|use_rviz:=false)
      controller_arguments+=("$argument") ;;
    start_camera:=true|start_camera:=false) start_camera="${argument#*:=}" ;;
    start_detector:=true|start_detector:=false) start_detector="${argument#*:=}" ;;
    start_icp:=true|start_icp:=false) start_icp="${argument#*:=}" ;;
    start_bridge:=true|start_bridge:=false) start_bridge="${argument#*:=}" ;;
    diagnostic_config:=?*) ;; # 记录器直接读取完整的启动参数
    controller_config:=?*) controller_arguments+=("$argument") ;;
    hardware_config:=?*) controller_arguments+=("$argument"); mtc_arguments+=("$argument") ;;
    sim_config:=?*) controller_arguments+=("$argument") ;;
    mtc_config:=?*) mtc_arguments+=("$argument") ;;
    camera_config:=?*) camera_arguments+=("$argument"); recorder_arguments+=("$argument") ;;
    vision_config:=?*)
      detector_arguments+=("$argument")
      model_arguments+=("$argument")
      icp_arguments+=("$argument") ;;
    foxglove_config:=?*) bridge_arguments+=("$argument") ;;
    yolo_python:=?*) detector_arguments+=("$argument") ;;
    pose_config:=?*) pose_arguments+=("$argument"); pnp_arguments+=("$argument") ;;
    pose_python:=?*) pose_arguments+=("$argument") ;;
    *) echo "未知或无效参数：$argument" >&2; usage >&2; exit 2 ;;
  esac
done

active_modes=("$mode")
# 两条视觉链路复用相机和 Bridge，用同一把流程锁避免重复启动。
if [[ "$mode" == pose ]]; then
  active_modes=(vision)
fi
if [[ "$debug" == false ]]; then
  active_modes=(mtc vision)
fi

source "$engineer_root/tools/internal/ros_env.sh"

# 同一工作区、同一 ROS 域中，每种模式只启动一套，避免同名控制器／状态话题冲突。
cd "$engineer_root"
mkdir -p "$engineer_root/.cache"
pipeline_lock_fds=()
for active_mode in "${active_modes[@]}"; do
  exec {pipeline_lock_fd}>"$engineer_root/.cache/${active_mode}_${ROS_DOMAIN_ID:-0}.lock"
  if ! flock -n "$pipeline_lock_fd"; then
    echo "本工作区 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} 的 ${active_mode} 流程已经在运行，请先在原终端按 Ctrl+C；本次未启动节点。" >&2
    exit 1
  fi
  pipeline_lock_fds+=("$pipeline_lock_fd")
done

if [[ ! -f "$engineer_root/ros2_ws/install/setup.bash" ]]; then
  echo "请先运行 ./build.sh" >&2
  exit 1
fi
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source "$engineer_root/ros2_ws/install/setup.bash"

pids=()
critical_pids=()
cleanup_started=false
wait_for_groups() {
  local shutdown_deadline=$((SECONDS + $1))
  local active pid
  while (( SECONDS < shutdown_deadline )); do
    active=false
    for pid in "${pids[@]}"; do
      if kill -0 -- "-$pid" 2>/dev/null; then
        active=true
      fi
    done
    if [[ "$active" == false ]]; then
      return 0
    fi
    sleep 0.1
  done
  return 1
}

cleanup() {
  if [[ "$cleanup_started" == true ]]; then
    return
  fi
  cleanup_started=true
  trap '' INT TERM
  # 每个 launch 使用独立进程组；终端 Ctrl+C 由这里统一转发，避免重复信号。
  # ros2 launch 收到 SIGINT 后负责关闭它启动的节点。
  for pid in "${pids[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  if ! wait_for_groups 12; then
    echo "部分启动进程未及时退出，向所属进程组发送 SIGTERM" >&2
    for pid in "${pids[@]}"; do
      kill -TERM -- "-$pid" 2>/dev/null || true
    done
    if ! wait_for_groups 4; then
      for pid in "${pids[@]}"; do
        kill -KILL -- "-$pid" 2>/dev/null || true
      done
    fi
  fi
  for pid in "${pids[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 0' INT TERM

start_launch() {
  local critical=true
  if [[ "$1" == --sidecar ]]; then
    critical=false
    shift
  fi
  echo "启动：$*"
  # Bash 后台任务默认忽略 SIGINT；进入 Python 前恢复，才能响应统一退出。
  setsid env --default-signal=INT,QUIT,TERM /usr/bin/python3 /opt/ros/humble/bin/ros2 launch "$@" &
  local launch_pid=$!
  pids+=("$launch_pid")
  if [[ "$critical" == true ]]; then
    critical_pids+=("$launch_pid")
  fi
}

# 独立旁路按启动器 PID 追踪生命周期，不持有流程锁，不参与核心进程退出判断。
if [[ -x ros2_ws/install/diagnostic_recorder/lib/diagnostic_recorder/recorder ]]; then
  owner_pid=$$
  (
    for fd in "${pipeline_lock_fds[@]}"; do exec {fd}>&-; done
    exec setsid env --default-signal=INT,QUIT,TERM /usr/bin/python3 -m diagnostic_recorder.watchdog \
      --owner "$owner_pid" --config "$startup_config" "${launch_arguments[@]}"
  ) </dev/null >>".cache/diagnostic_${ROS_DOMAIN_ID}.log" 2>&1 &
else
  echo "未安装诊断记录器，请重新构建工作区" >&2
fi

# 各模式的启动列表只在这里维护，不把视觉实验混入默认机械臂系统。
if [[ "$mode" == vision || "$debug" == false ]]; then
  if [[ "$start_camera" == true ]]; then
    start_launch camera_driver camera_driver.launch.py "${camera_arguments[@]}"
  fi
  if [[ "$debug" == false ]]; then
    start_launch vision_manager supervisor.launch.py "${detector_arguments[@]}" "${pose_arguments[@]}" \
      "start_detector:=$start_detector" "start_icp:=$start_icp"
  elif [[ "$start_detector" == true ]]; then
    start_launch yolo_detector yolo_detector.launch.py "${detector_arguments[@]}"
    if [[ "$start_icp" == true ]]; then
      start_launch model_cloud_publisher model_cloud_publisher.launch.py "${model_arguments[@]}"
      start_launch icp_registration icp_registration.launch.py "${icp_arguments[@]}"
    fi
  fi
  if [[ "$start_bridge" == true ]]; then
    start_launch --sidecar camera_driver foxglove_bridge.launch.py "${bridge_arguments[@]}"
  fi
  start_launch --sidecar video_recorder video_recorder.launch.py "${recorder_arguments[@]}"
fi
if [[ "$mode" == pose && "$debug" == true ]]; then
  if [[ "$start_camera" == true ]]; then
    start_launch camera_driver camera_driver.launch.py "${camera_arguments[@]}"
  fi
  if [[ "$start_detector" == true ]]; then
    start_launch pose_detector pose_detector.launch.py "${pose_arguments[@]}"
    start_launch pnp_solver pnp_solver.launch.py "${pnp_arguments[@]}"
  fi
  if [[ "$start_bridge" == true ]]; then
    start_launch --sidecar camera_driver foxglove_bridge.launch.py "${bridge_arguments[@]}"
  fi
  start_launch --sidecar video_recorder video_recorder.launch.py "${recorder_arguments[@]}"
fi
if [[ "$mode" == mtc || "$debug" == false ]]; then
  start_launch sim_controller sim_controller.launch.py "${controller_arguments[@]}"
  start_launch moveit_config moveit.launch.py
  start_launch engineer_mtc engineer_mtc.launch.py "${mtc_arguments[@]}"
fi

# 旁路不参加核心故障监测，但保留在 pids 中参与统一清理。
# 关闭所有主链路开关时只剩录像，等待它自身结束即可。
if (( ${#critical_pids[@]} == 0 )); then
  echo "未启动主链路进程，仅运行录像旁路"
  set +e
  wait "${pids[@]}"
  exit "$?"
fi

# 任一核心 launch 退出时停止整套系统；旁路录像退出不触发此等待。
set +e
wait -n "${critical_pids[@]}"
child_status=$?
set -e
if (( child_status == 0 )); then
  child_status=1
fi
echo "ROS launch 进程已退出，停止整套系统（状态码 $child_status）" >&2
exit "$child_status"
