# 毕业论文

ROS 2 Humble/Gazebo Classic 阿克曼无人车与多传感器融合定位研究项目。

## 当前完成情况

- 模块一车辆建模与 Gazebo 仿真已完成：阿克曼 URDF/XACRO、IMU、LiDAR、Camera、GPS、TF 和 `/joint_states`。
- `/cmd_vel` 转角接口适配已完成：`ackermann_cmd_adapter` 将目标前轮转角转换为插件所需车体角速度。
- 静止、直行、转向、停车动态验收已通过；转向关节阻尼已按单变量实验固化为 `0.1`。
- 阶段三传感器接口与无界面运行验收已通过，详见 [SENSOR_VALIDATION.md](SENSOR_VALIDATION.md)。

## 后续工作

1. 传感器实车几何、质量和噪声参数标定。
2. 实现 C++ Pure Pursuit 控制器。
3. 实现粒子滤波融合定位与 0.05 m 已知栅格地图约束。
4. 实现多车状态共享和相对观测协同定位。
