#!/usr/bin/env bash
# WSLg 三车直行显示入口。默认保留 Gazebo 原生窗口，不从 Windows 强制调整大小。需要 RViz2 时传入 --with-rviz。
set -e
cd "$(dirname "$0")"
case "$*" in
  ''|--gazebo-only) rviz=false ;;
  --with-rviz) rviz=true ;;
  *) echo "用法: $0 [--gazebo-only|--with-rviz]" >&2; exit 2 ;;
esac

# Weston 重启后旧日志仍在，只看最近一次启动的状态。
if [[ -r /mnt/wslg/weston.log ]]; then
  state=$(awk '/RDP backend: use_gfxredir =/ {v=$NF} END {print v}' /mnt/wslg/weston.log)
  if [[ "$state" == 0 ]]; then
    echo 'WSLg 图形共享未启用，可能只有任务栏图标。请先恢复图形服务，尚未启动仿真。' >&2
    exit 1
  fi
fi
source /opt/ros/humble/setup.bash
source install/local_setup.bash
# 让 Mesa 自动选择 WSL 的 D3D12 显卡。只影响本次启动。
unset LIBGL_ALWAYS_SOFTWARE
export QT_QPA_PLATFORM=xcb GAZEBO_MODEL_DATABASE_URI='' PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-94}"
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11494}"
exec ros2 launch single_vehicle_localization parallel_bias.launch.py \
  gui:=true rviz:="$rviz" capture:=false use_lidar:=true simulate_uwb:=true
