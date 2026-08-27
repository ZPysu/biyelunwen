#!/bin/bash
# 展开 XACRO 并去掉 <?xml?> 声明（避免 ros2_control 参数解析错误）
# 调用前需确保已 source /opt/ros/<distro>/setup.bash
if ! command -v xacro &>/dev/null; then
    echo "[xacro_no_xmldecl.sh] ERROR: xacro 命令未找到，请先 source ROS 环境" >&2
    exit 1
fi
xacro "$@" 2>&1 | sed '/^<?xml/d'
