# 阶段三传感器接口与运行验收记录

## 验收范围

本阶段验证 `veh_model_description` 的 IMU、LiDAR、Camera、GPS 传感器接口，以及 `/tf` 动态 TF。测试使用 ROS 2 Humble、Gazebo Classic 11.10.2，GUI 关闭，GPS 噪声参数为默认 `2.0 m`。

## 配置契约

| 传感器 | Gazebo 类型 | 频率 | ROS 话题 | 坐标帧 |
|---|---|---:|---|---|
| IMU | `imu` | 100 Hz | `/imu` | `imu_link` |
| LiDAR | `ray` | 10 Hz | `/scan` | `lidar_link` |
| Camera | `depth` | 10 Hz | `/camera_sensor/image_raw` | `camera_optical_link` |
| GPS | `gps` | 1 Hz | `/gps/fix` | `gps_link` |

配置契约由 `test_model_configuration.py` 固定检查，当前结果为 **13 passed**。

## 运行验收

`test_sensor_runtime.py` 启动完整车辆、Gazebo、`robot_state_publisher` 和 Ackermann 适配节点，实际订阅四类传感器及 `/tf`。验收内容包括：

- IMU、LiDAR、GPS、Camera 均持续发布；
- `/tf` 存在动态变换；
- IMU、GPS、TF 数值无 NaN/Inf；
- LiDAR 允许标准的 `+inf` 无回波值，仅拒绝 NaN 和负无穷；
- 进程退出码正常。

运行命令：

```bash
source /opt/ros/humble/setup.bash
source /home/zhaipeng/ros2/install/setup.bash
cd /home/zhaipeng/ros2/build/veh_model_description
ctest -R sensor_runtime -V --output-on-failure
```

结果：**sensor_runtime passed**，运行时间约 5.1 s。

## 质量门禁

阶段三收尾测试（排除耗时的车辆 rest/straight/turn/stop 重复运行）共 **9/9 passed**：适配器单测、传感器运行、模型配置、cppcheck、flake8、CMake lint、pep257、uncrustify、xmllint。

## 结论与边界

阶段三的传感器接口和仿真运行验收已完成。传感器实车几何、质量和噪声标定尚未完成；粒子滤波、已知栅格地图和多车协同定位属于后续阶段。
