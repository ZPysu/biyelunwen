#!/bin/bash
set -e

cd /home/zhaipeng/ros2
source /opt/ros/humble/setup.bash
source install/setup.bash

echo "=========================================="
echo "  veh_model_description 全面验证"
echo "=========================================="

# 1. XACRO 处理验证
echo ""
echo "=== 1. XACRO 处理 ==="
xacro install/veh_model_description/share/veh_model_description/urdf/veh/complete_vehicle.urdf.xacro > /tmp/test_vehicle.urdf 2>&1
check_urdf /tmp/test_vehicle.urdf
echo "XACRO + check_urdf: PASS"

# 2. 启动 Gazebo 仿真
echo ""
echo "=== 2. 启动 Gazebo 仿真 ==="
ros2 launch veh_model_description gazebo_sim.launch.py gui:=false &
LAUNCH_PID=$!

# 等待 spawn 完成（最多 30 秒）
echo "等待 Gazebo + spawn..."
for i in $(seq 1 30); do
    if ros2 service list 2>/dev/null | grep -q "/spawn_entity"; then
        sleep 2  # 等 spawn 完成
        break
    fi
    sleep 1
done

# 3. 话题检查
echo ""
echo "=== 3. ROS 话题列表 ==="
ros2 topic list 2>/dev/null | sort

# 4. 关键话题检查
echo ""
echo "=== 4. 关键话题检查 ==="
EXPECTED_TOPICS="/cmd_vel /odom /scan /imu /joint_states /tf /clock"
for t in $EXPECTED_TOPICS; do
    if ros2 topic list 2>/dev/null | grep -q "^${t}$"; then
        echo "  $t ✓"
    else
        echo "  $t ✗ MISSING"
    fi
done

# 5. 传感器话题（camera/gps 可能有不同命名）
echo ""
echo "=== 5. 传感器话题详情 ==="
ros2 topic list 2>/dev/null | grep -E "camera|gps|depth|point" || echo "  (no camera/gps specific topics found)"

# 6. 发送速度指令
echo ""
echo "=== 6. 发送 /cmd_vel 指令 ==="
ros2 topic pub --times 3 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.1}}" 2>/dev/null
sleep 3
echo "  速度指令已发送"

# 7. 检查里程计
echo ""
echo "=== 7. 里程计 /odom 输出 ==="
timeout 5 ros2 topic echo --once /odom 2>/dev/null | head -25 || echo "  未收到 /odom 数据"

# 8. TF 检查
echo ""
echo "=== 8. TF odom -> base_footprint ==="
timeout 3 ros2 tf echo odom base_footprint 2>/dev/null | head -10 || echo "  TF odom->base_footprint 不可用"

# 9. 检查 joint_states
echo ""
echo "=== 9. /joint_states 检查 ==="
timeout 3 ros2 topic echo --once /joint_states 2>/dev/null | head -30 || echo "  未收到 /joint_states"

# 10. Gazebo 日志错误检查
echo ""
echo "=== 10. Gazebo 运行日志 ==="
LATEST_LOG=$(ls -td /home/zhaipeng/.ros/log/2026* 2>/dev/null | head -1)
if [ -n "$LATEST_LOG" ] && [ -f "$LATEST_LOG/launch.log" ]; then
    grep -iE "error|exception" "$LATEST_LOG/launch.log" | grep -v "Address already" | tail -5 || echo "  无严重错误 ✓"
    echo ""
    echo "--- 插件加载日志 ---"
    grep -iE "ackermann|lidar|imu|camera|gps|sensor|plugin|subscri|advertise" "$LATEST_LOG/launch.log" | tail -15 || echo "  无插件日志"
fi

# 清理
echo ""
echo "=== 清理 ==="
kill $LAUNCH_PID 2>/dev/null
wait $LAUNCH_PID 2>/dev/null
killall gzserver 2>/dev/null
echo "测试完成"
