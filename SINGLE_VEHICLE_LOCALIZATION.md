# 单车粒子滤波定位阶段说明

## 当前状态

- GPS/北斗经纬度到 `map` 局部坐标转换：已实现。
- 500 粒子 GPS+IMU 阿克曼粒子滤波：已实现并完成无界面运行验收。
- 已知 `0.05 m` 栅格地图和非对称试验场：已实现。
- LiDAR 似然场：代码与核心测试已完成，`5.0 m` 噪声运行结果尚未达到验收阈值。
- 多车协同、RTK、Camera辅助约束：不属于当前阶段。

## 数据流

`/gps/fix → gps_to_local → /gps/local_pose`

`/imu + /cmd_vel + /gps/local_pose + /map + /scan → particle_filter_node`

输出：`/pf/pose`、`/pf/particles`、`/pf/neff`、`/pf/resample_count`。

## 一键演示

```bash
cd /home/zhaipeng/ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch single_vehicle_localization localization_demo.launch.py \
  gui:=true rviz:=true gps_noise_stddev:=2.0 use_lidar:=false \
  record_metrics:=true
```

评价数据默认输出到 `/tmp/localization_metrics.csv`。

## 已验证结果

- 粒子滤波、GPS转换、距离场和速度约束共四组定向核心测试通过。
- `2.0 m` GPS噪声、随机种子42、组合路径：680个样本，平面RMSE `0.525 m`，平均误差 `0.493 m`，最大误差 `0.661 m`。
- 定位输出未发现 NaN 或 Inf。

## 待调定项

LiDAR融合在当前 `5.0 m` GPS噪声运行中RMSE为 `2.52 m`，未达到 `<2.0 m` 目标；需要继续检查Gazebo后段轨迹跳变、观测权重尺度与重采样频率。本结果不得在论文中表述为已经通过。

## 2026-09-07 基线修复验收

- 修复速度 PID 微分项引起的失稳，默认 linear_velocity_pid_d=0.0；连续静止/直行/停车/转弯验收通过。
- PF 用 IMU 状态时间发布并拒绝重复时间戳；metrics 使用参考轨迹时间插值、航向环绕处理并逐行落盘。
- 本次 65.026 s 组合路径：GPS 2.0 m、500 粒子、PF 种子42、LiDAR关闭，RMSE 0.496757 m，最大误差 0.724783 m；2094 条指标，非递增时间戳0。实际最高速度0.490035 m/s，终点距离误差0.136498 m。
- 这是单次修复验收，历史0.525 m保留为历史记录，不代表多种子统计；LiDAR状态仍为待调定。
- 控制仍依赖Gazebo世界型 /odom，不能表述为已经完成基于PF的Nav2自主导航。
- 证据：Windows Documents/ros2_baseline_fix/20260907_174737/verified_run。

## 2026-09-16 EKF/PF 单次联合仿真

- 已实现独立 C++ EKF 基线，状态为 `[x, y, θ, v]`，与 PF 共用 IMU、`/cmd_vel` 和 `/gps/local_pose` 输入，输出 `/ekf/pose`；未引入 SLAM、VIO 或新控制栈。
- 仅运行一次组合路径：GPS 噪声 2.0 m、PF 500 粒子/种子42、LiDAR关闭。475 条 EKF 与475条 PF输出无非递增时间戳；共同评价样本365条。
- 单次结果：EKF 平面 RMSE 0.500118 m、最大误差0.695446 m、平均航向误差0.012046 rad；PF 平面 RMSE0.506233 m、最大误差0.704571 m、平均航向误差0.018365 rad。
- 车辆最高速度0.524467 m/s，终点距离误差0.139524 m，最终速度0.000091 m/s；EKF 无无效协方差，两个启动进程均正常退出。
- 以上只证明本次2.0 m噪声联合接入可运行，不代表多种子统计或算法优劣结论。时钟回退恢复逻辑已实现但节点级测试通信未闭环，状态标记为待验证。
- 证据：`C:/Users/zhaipeng/Documents/ros2_ekf_baseline/20260916_minimal/joint_run`。

## 2026-09-16 LiDAR 似然场开发调整

- 已实现：沿用现有 0.05 m 已知地图、PF 状态和 ROS 接口，将单帧有效激光束累计对数似然按有效束数归一化；抽束、地图外惩罚、+inf 处理和低方差重采样逻辑保持不变。
- 开发中：已按计划使用 5.0 m GPS 噪声、LiDAR 开启运行一次开发仿真，产生 3034 条连续有效定位指标记录（约 0.215–93.256 s）；本次仅观察运行和输出，不设置 RMSE 门槛，不作为阶段验收或论文结论。运行记录：C:/Users/zhaipeng/Documents/ros2_lidar_dev_20260916。
- 待正式实验：LiDAR 参数定标、完整噪声对比、正式统计和论文图表整理。
