# 巡检车 IMU 误差模型与数据来源

## 当前适用范围

低速平地、水平静止起步。以车体前、左、上为正方向，IMU 安装在后轴上方，名义轴与车体平行。使用三轴比力（m/s²）与三轴角速度（rad/s），不使用磁力计或绝对航向。没有用 R2 芯片型号推断本车噪声。以下说明仅对应源码设计，尚未进行运行验证。

## 输入与输出

- Gazebo 的 /imu 保留 100 Hz 六轴白噪声和启动偏置。默认仿真单帧标准差为加速度 0.017 m/s²、角速度 0.0002 rad/s，均为旧模型参数。附带四元数来自仿真姿态，只供 message 模式对照。
- motion_frontend 按 config/motion_gazebo.yaml 处理测量。/motion/imu_raw 为叠加可选误差后的六轴测量，含重力效应，姿态标记为不可用。输入已带白噪声与启动偏置，前端不重复注入。
- 默认 level_gyro 模式要求已知水平起步。两轮持续静止、无运动指令且惯性数据稳定至少 1 秒、至少 80 帧后，估计纵向零偏和三轴陀螺零偏。运动时利用去偏陀螺传播重力方向，避免把车辆加速误认为俯仰。/motion/bias 仅报告纵向和横摆两项初值。/motion/imu 仅提供去重力、去初始偏置的纵向加速度和横摆率。
- localization_demo.launch.py 启动前端，控制器与 PF 等待 /motion/ready。ekf_baseline.launch.py 复用同一前端。前端模式不再固定扣除 0.1 m/s²。直接独立启动 PF/EKF 仍默认使用原始 /imu 和历史固定偏置。不可把同源原始与处理后的 IMU 当作独立观测。
- 时间回退重置初始化；默认路径遇到超过 50 ms 的 IMU 间断后等待重新静止。就绪信号用于初始化，不承担通信故障监控。

## 参数与局限

- 附加误差按 x、y、z 独立配置，默认全零。安装残差采用弧度，比例误差为相对值，偏置随机游走按每平方根秒给定。相关时间为零时使用随机游走，正值时采用一阶相关偏置。随机种子只控制新增过程。仿真关闭时拒绝非零注入。
- 单帧协方差只传播测量白噪声，不包含积分漂移、启动估计误差和安装系统误差。水平初始化不能区分初始坡度与纵向偏置，长时间运行存在陀螺积分漂移。坡道或长时间实车运行前应使用独立标定及可靠的倾角估计。实车应先核对轴向、单位、时间戳和具体扩展板。
- 此阶段没有实现自适应滤波。定位器保留原有运动预测及指令辅助，编码器在此处用于静止判断。

## 参考依据

- 亚博 [V3.0 扩展板](https://www.yahboom.net/study/ROSMASTER-R2/9961/) 使用 ICM20948，[九轴采集示例](https://www.yahboom.net/study/ROSMASTER-R2/5803/) 使用 MPU9250。两者不能据此认定为用户实车型号。[ROS 2 状态估计教程](https://www.yahboom.com/build.html?id=6863&cid=552) 区分原始测量与滤波输出。本阶段只跟踪重力方向，不复刻完整 Madgwick 航姿系统。
- [Gazebo Classic IMU](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/sensors/ImuSensor.cc) 与 [ROS 2 插件](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_imu_sensor.cpp) 用于核对姿态来源。
- [Kalibr 噪声模型](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model) 和 [RotorS IMU 插件](https://github.com/ethz-asl/rotors_simulator/blob/master/rotors_gazebo_plugins/src/gazebo_imu_plugin.cpp) 用于区分单帧噪声与慢变偏置，参考离散化方法，不沿用其他平台参数。
