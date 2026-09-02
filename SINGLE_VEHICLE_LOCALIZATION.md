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
