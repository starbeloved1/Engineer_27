#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ ! -x "$root/ros2_ws/install/engineer_mtc/lib/engineer_mtc/pick_benchmark" ]]; then
  echo "请先在 Engineer_27 运行 ./build.sh -j4 --packages-up-to engineer_mtc moveit_config" >&2
  exit 1
fi
source "$root/ros2_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 PYTHONDONTWRITEBYTECODE=1
if [[ ${1:-} == sweep ]]; then
  shift
  exec /usr/bin/python3 "$root/tools/benchmark/sweep.py" "$@"
fi
if [[ ${1:-} == planning ]]; then
  shift
  exec /usr/bin/python3 "$root/tools/benchmark/planning.py" "$@"
fi
exec /usr/bin/python3 "$root/tools/benchmark/replay.py" "$@"
