#!/usr/bin/env bash
# 以实际运行 ROS 的普通用户执行。仅系统管理操作需要提权。
set -euo pipefail
dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$dir/../.." && pwd)"
unit=engineer27.service
destination="/etc/systemd/system/$unit"

render_unit() {
  local user home venv
  user="${SUDO_USER:-$(id -un)}"
  home="$(getent passwd "$user" | cut -d: -f6)"
  venv="${VIRTUAL_ENV:-$home/venv}"
  if [[ "$user" == root || ! "$user" =~ ^[a-zA-Z0-9_.-]+$ ]]; then
    echo '请使用运行 ROS 的普通用户执行本脚本。' >&2
    return 1
  fi
  for path in "$root" "$home" "$venv"; do
    if [[ ! "$path" =~ ^/[a-zA-Z0-9_./+-]+$ ]]; then
      echo "服务路径必须为绝对路径且不含空格或特殊字符：$path" >&2
      return 1
    fi
  done
  sed -e "s|^User=.*|User=$user|" \
      -e "s|^Environment=HOME=.*|Environment=HOME=$home|" \
      -e "s|^Environment=VIRTUAL_ENV=.*|Environment=VIRTUAL_ENV=$venv|" \
      -e "s|/home/jetson/Engineer_27|$root|g" "$dir/$unit"
}

admin() {
  if (( EUID == 0 )); then "$@"; else sudo -- "$@"; fi
}

case "${1:-help}" in
  preview) render_unit ;;
  install)
    [[ -r "$root/ros2_ws/install/setup.bash" ]] || { echo '请先运行 ./build.sh' >&2; exit 1; }
    python3 -m json.tool "$root/config/1.json" >/dev/null
    tmp="$(mktemp -d)"
    trap 'rm -f "$tmp/$unit"; rmdir "$tmp"' EXIT
    render_unit >"$tmp/$unit"
    systemd-analyze verify "$tmp/$unit"
    admin install -m 0644 "$tmp/$unit" "$destination"
    admin systemctl daemon-reload
    admin systemctl enable "$unit"
    echo '已启用开机启动，当前进程不变。立即应用请执行 manage.sh restart。'
    ;;
  start|stop|restart|enable|disable) admin systemctl "$1" "$unit" ;;
  status)
    systemctl show "$unit" -p UnitFileState -p ActiveState -p SubState -p MainPID -p NRestarts -p ExecStart
    systemctl status --no-pager "$unit"
    ;;
  logs) journalctl --no-pager -n 100 -u "$unit" ;;
  follow) journalctl -f -u "$unit" ;;
  uninstall)
    admin systemctl disable --now "$unit"
    admin rm -f "$destination"
    admin systemctl daemon-reload
    ;;
  *)
    echo "用法：$0 preview|install|start|stop|restart|status|logs|follow|enable|disable|uninstall"
    [[ "${1:-help}" == help || "$1" == --help ]]
    ;;
esac
