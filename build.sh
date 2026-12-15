#!/usr/bin/env bash
# 与 run.sh 同级；构建结果使用标准 ros2_ws/build、install、log 目录。
set -eo pipefail
engineer_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
engineer_jobs="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
engineer_jobs_explicit=false
engineer_build_args=()
while (($#)); do
  case "$1" in
    -j|--jobs)
      if (($# < 2)); then
        echo "错误：$1 后需要正整数线程数" >&2
        exit 2
      fi
      engineer_jobs="$2"
      engineer_jobs_explicit=true
      shift 2
      ;;
    -j[0-9]*|--jobs=*)
      engineer_jobs="${1#-j}"
      engineer_jobs="${engineer_jobs#--jobs=}"
      engineer_jobs_explicit=true
      shift
      ;;
    *) engineer_build_args+=("$1"); shift ;;
  esac
done
if [[ ! "$engineer_jobs" =~ ^[1-9][0-9]*$ ]]; then
  echo "错误：编译线程数必须为正整数：$engineer_jobs" >&2
  exit 2
fi
# 只隔离本构建进程继承的旧工作区路径，确保安装环境不串到历史 .cache。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="$engineer_jobs"
# colcon 为 Make 追加的 -j/-l 会覆盖 CMake 环境变量，需同时设置 MAKEFLAGS。
# 显式 -j 优先；未显式指定时保留调用者已有的 Make 并发设置。
if "$engineer_jobs_explicit" || [[ ! " ${MAKEFLAGS:-} " =~ [[:space:]]-?(j|l|--jobs|--load-average)([[:space:]=0-9]|$) ]]; then
  export MAKEFLAGS="${MAKEFLAGS:+$MAKEFLAGS }-j$engineer_jobs"
fi
engineer_cache_args=()
if command -v ccache >/dev/null 2>&1; then
  engineer_cache_args+=("-DCMAKE_CXX_COMPILER_LAUNCHER=$(command -v ccache)")
fi
cd "$engineer_root/ros2_ws"
# Humble 消息生成器还使用旧版 FindPythonInterp，需要同时指定 PYTHON_EXECUTABLE。
/usr/bin/colcon build --symlink-install --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 "${engineer_cache_args[@]}" "${engineer_build_args[@]}"
