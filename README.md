# 基于粒子滤波的北斗多源融合多车协同定位研究

本项目面向硕士学位论文，基于 ROS 2 Humble 与 Gazebo Classic 构建阿克曼无人车仿真平台，研究北斗低成本定位、IMU/LiDAR 等多源信息融合、粒子滤波单车定位及多车协同定位方法。

## 当前完成情况

- 模块一车辆建模与 Gazebo 仿真已完成：阿克曼 URDF/XACRO、IMU、LiDAR、Camera、GPS、TF 和 `/joint_states`。
- `/cmd_vel` 转角接口适配已完成：`ackermann_cmd_adapter` 将目标前轮转角转换为插件所需车体角速度。
- 静止、直行、转向、停车及传感器无界面验收已通过。
- GPS 噪声支持 `0.5/2.0/5.0 m` 三档配置。
- C++ Pure Pursuit 路径跟踪已完成：动态预瞄、路径裁剪、目标点插值、终点减速和组合路径演示均已接入。
- 单车GPS+IMU粒子滤波定位已实现：500粒子、IMU预测、GPS杠杆臂观测、Neff与低方差重采样；2.0 m噪声组合路径RMSE为0.525 m。
- LiDAR似然场核心已实现，5.0 m噪声运行尚未达到验收阈值，继续作为待调定项。

## Pure Pursuit 演示

```bash
cd /home/zhaipeng/ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select veh_model_description pure_pursuit_controller
source install/setup.bash
ros2 launch pure_pursuit_controller pure_pursuit_demo.launch.py \
  gui:=true rviz:=true path_type:=combined
```

`path_type` 可选择 `straight`、`arc` 或 `combined`。控制器订阅 `/reference_path` 和 `/odom`，发布 `/cmd_vel`、`/lookahead_point` 与 `/executed_path`。其中 `/cmd_vel.angular.z` 仍表示目标前轮转角。

## 后续工作

1. 传感器实车几何、质量和噪声参数标定。
2. 调定 LiDAR 似然场并完成三档GPS噪声对比实验。
3. 整理单车定位轨迹图、RMSE表格和中期答辩材料。
4. 实现多车状态共享和相对观测协同定位。

传感器验收见 [SENSOR_VALIDATION.md](SENSOR_VALIDATION.md)，单车定位阶段见 [SINGLE_VEHICLE_LOCALIZATION.md](SINGLE_VEHICLE_LOCALIZATION.md)，资料索引见 [REFERENCE_MATERIALS.md](REFERENCE_MATERIALS.md) 与 [RESEARCH_REFERENCE_SUMMARY.md](RESEARCH_REFERENCE_SUMMARY.md)。
