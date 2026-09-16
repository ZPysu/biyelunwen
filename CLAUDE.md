# 毕业论文项目

## 论文基本信息
- 题目：基于粒子滤波的北斗多源融合多车协同定位研究
- 研究方向：粒子滤波 / 低成本GPS多传感器融合 / 多车协同定位 / 0.05m栅格地图（已知先验地图）
- **研究原则：不使用SLAM**（2026-08-26 调整确定）
- 学位类型：硕士
- 专业：车辆工程
- 开发环境：WSL2 + ROS2 Humble + Gazebo Classic 11.10.2
- ROS2 版本：Humble（已确认）

## ⭐ 研究方案调整说明（2026-08-26，来源：桌面 `计划.doc`）

### 一、调整目的
原方案总体方向正确，但部分算法设计存在**研究范围过大、技术路线冲突**的问题。
调整目标：
1. 保留低成本GPS、多传感器融合、多车协同定位核心方向；
2. 保证"不使用SLAM"的研究原则；
3. 降低算法复杂度，提高硕士论文可完成性；
4. 强化定位算法创新性。

### 二、总体技术路线调整
**原方案问题**：所有传感器直接进入粒子滤波 → 状态维度增加导致粒子退化；Camera定位方法不明确；多车联合优化复杂度过高。

**调整后方案**：粒子滤波作为融合框架，各传感器通过不同观测模型参与权重更新：
```
                 GPS
                  |
          IMU + 运动模型
                  ↓
             粒子滤波预测
                  ↑
 LiDAR -------- 地图约束
 Camera ------- 辅助观测
 多车相对位置约束
                  ↓
            最终定位结果
```

### 三、模块一：车辆建模与仿真平台调整
- **保留不变**：ROS2 Humble、Gazebo Classic、阿克曼车辆模型、URDF/XACRO、IMU、LiDAR、Camera、GPS
- **增加**：车辆运动学模型（用于粒子滤波预测阶段）
  - 状态：X=[x, y, θ, v]，控制：U=[a, δ]
  - 运动模型：ẋ=v·cosθ, ẏ=v·sinθ, θ̇=(v/L)·tanδ, v̇=a

### 四、模块二：粒子滤波定位算法调整
**调整1：GPS模型优化**
- 原问题：仿真GPS误差 σ=0.2m 接近RTK GPS，不符合低成本GPS研究目标
- 修改：设置多种GPS误差模型
  | 场景 | GPS误差 |
  |------|---------|
  | 良好环境 | 0.5m |
  | 普通环境 | 2m |
  | 复杂环境 | 5m |
- 实验验证：不同GPS误差情况下多传感器融合定位性能

**调整2：Camera定位方式**
- 原问题：Camera容易扩展为VIO/视觉SLAM，与"不使用SLAM"原则冲突
- 修改：Camera作为**辅助观测**，不参与主要里程计计算
  - 方案1：多车相对定位（AprilTag / 车辆目标检测）→ 输出车辆相对距离、相对角度
  - 方案2：环境特征辅助（航向修正 / 位置校正）

### 五、模块三：栅格地图调整
- **删除**：Cartographer / Gmapping（均属SLAM算法，与"不使用SLAM"冲突）
- **修改**：采用**已知环境栅格地图**，来源：Gazebo环境生成 / CAD地图转换 / 离线地图
- 论文描述："本研究不考虑在线地图构建问题，采用已知环境栅格地图作为定位和导航先验"
- 栅格地图参数：`nav_msgs/OccupancyGrid`，resolution=0.05m，栅格值：0空闲 / 100障碍 / -1未知
- **新增：激光似然场模型**：LaserScan → 地图匹配 → 距离计算 → 粒子权重更新
  - 作用：提高GPS漂移环境、GPS遮挡环境的定位稳定性

### 六、模块四：多车协同定位调整（三级方案）
**第一阶段：车辆状态共享**
- 发送内容：vehicle_id、pose、velocity、covariance、timestamp
- ROS2命名空间：veh1/、veh2/、veh3/

**第二阶段：相对约束协同定位（论文重点）**
- 获取车辆间距离/角度，来源优先级：1. UWB → 2. AprilTag → 3. LiDAR车辆检测
- 形成约束：Z_ij = X_j - X_i，加入粒子滤波权重更新

**第三阶段：因子图优化（扩展）**
- 作为后续研究，不作为论文主体
- 原因：同时涉及粒子滤波+多车融合+图优化，研究范围过大

### 七、最终技术路线
低成本GPS + IMU运动模型 + LiDAR地图约束 + Camera辅助观测 + 多车相对约束
→ 协同粒子滤波定位 → 0.05m栅格地图 → ROS2 Nav2导航

### 八、需要删除或弱化的内容
| 内容 | 处理 |
|------|------|
| Cartographer在线建图 | 删除 |
| Gmapping | 删除 |
| VIO | 删除 |
| Camera作为主要定位源 | 修改（降为辅助观测） |
| 完整因子图优化 | 降低为扩展 |
| 所有传感器直接融合PF | 修改（分观测模型参与权重） |

### 九、修改后的研究重点（论文重点）
1. 低成本GPS条件下多传感器粒子滤波定位方法
2. 基于栅格地图约束的定位优化方法
3. 基于车间相对约束的多车协同定位方法

## 论文目录（2026-08-26 调整后）
```
第一章 绪论
第二章 无人车建模与ROS2仿真平台
  2.1 ROS2系统架构
  2.2 阿克曼车辆运动学模型
  2.3 Gazebo无人车模型
  2.4 多传感器仿真
  2.5 Pure Pursuit控制器
第三章 基于粒子滤波的多传感器融合定位
  3.1 定位系统框架
  3.2 粒子滤波理论
  3.3 IMU预测模型
  3.4 GPS观测模型
  3.5 LiDAR观测模型
  3.6 Camera辅助约束
第四章 基于栅格地图约束的定位优化
  4.1 栅格地图模型
  4.2 0.05m地图建立
  4.3 激光似然场模型
  4.4 地图约束粒子滤波优化
第五章 多车协同定位与导航
  5.1 多车通信模型
  5.2 相对观测模型
  5.3 协同粒子滤波
  5.4 ROS2导航实验
第六章 实验与结果分析
第七章 总结与展望
```

## 当前进度
- 阶段：模块二——已知地图与单车粒子滤波进行中；GPS+IMU 基线已验收，LiDAR 似然场待调定，多车协同未开始
- 已完成：
  - ✅ veh_model_description 包：阿克曼车辆 URDF/XACRO 模型 + 4 传感器 Gazebo 插件
  - ✅ Gazebo Classic 仿真启动：spawn 成功，/cmd_vel 订阅正常，/odom 输出正常
  - ✅ display.launch.py（RViz 可视化）+ gazebo_sim.launch.py（Gazebo 仿真）
  - ✅ 代码审查 + 修复：硬编码路径、死代码清理、box_inertia 参数修正、参数标注
  - ✅ Phase 0 环境热身验证通过（2026-08-24）：colcon 编译、Gazebo spawn（4s）、传感器频率（/imu 99.9Hz、/scan 10.0Hz、/gps/fix 1.0Hz、camera 6.2Hz）、/odom 驱动测试、静态+动态 TF 全部通过
  - ✅ joint_states 修复：gazebo_control_plugin.xacro 新增 gazebo_ros_joint_state_publisher 插件，6 关节状态上报，车轮/转向动态 TF 补全（TF 树完整）
  - ✅ 阶段二 Ackermann 接口适配：新增 ackermann_cmd_adapter，外部转角语义转换为插件车体角速度；静止/直行/转向/停车验收通过
  - ✅ 阶段三传感器接口验收：新增配置契约与无界面运行测试，IMU/LiDAR/Camera/GPS及动态 TF 验收通过（详见 SENSOR_VALIDATION.md）
  - ✅ GPS 低成本多档噪声：启动参数支持 0.5/2.0/5.0 m 三档配置
  - ✅ Pure Pursuit 控制器：C++ 动态预瞄、路径裁剪/插值、终点减速及 Gazebo 组合路径闭环验收通过
  - ✅ GPS+IMU单车粒子滤波：500粒子、IMU/控制预测、GPS杠杆臂观测、Neff和低方差重采样；2.0m噪声组合路径RMSE 0.525m
  - 🟡 LiDAR似然场：距离场与权重更新已实现，5.0m噪声运行尚未达到验收阈值
- 待完成：
  - ⬜ 传感器参数实车校准（几何/质量/噪声）
  - ⬜ LiDAR似然场调定与三档GPS噪声正式对比实验
- 阻塞问题：暂无

## 参考文件清单
| 文件 | 用途 | 状态 |
|------|------|------|
| `计划.doc` (桌面) | **研究方案调整说明（2026-08-26）** — 技术路线全面调整依据 | 已读取，已整合入本文件 |
| `akm_ws/` (微信) | 阿克曼小车仿真+GPS导航参考代码 — fishbot_description + fishbot_navigation2 | 已扫描 |
| `ros2 run turtlesim turtlesim.docx` (微信) | Yahboom ROS2小车实验手册 — 基础编程参考 | 已读取 |
| `RO多车协同技术文档.docx` (桌面) | **论文核心技术方案** — 四大模块详细设计（部分内容已被 计划.doc 调整覆盖） | 已读取 |
| `模块一技术文档.docx` (桌面) | **模块一详细设计** — 车辆运动学、传感器挂载规范、Pure Pursuit控制器 | 已读取 |
| `akm_ws/frames_*.pdf` | TF坐标帧图 ×2 | 待分析 |

## 书籍资料（F:\书籍资料\）
| 编号 | 资料 | 作者/来源 | 类型 | 相关度 | 核心价值 |
|------|------|----------|------|--------|----------|
| A | `slam_in_autonomous_driving` | 高翔 | 书籍+源码(C++/ROS1) | ⭐⭐⭐⭐⭐ | ESKF融合定位、似然场模型、图优化(g2o)、GPS+LiDAR多传感器融合 → 模块二/四最核心算法参考 |
| B | `ROS2入门与实践` | 刘相权、张万杰 | 书籍+源码(C++/ROS2 Humble) | ⭐⭐⭐ | ROS2 C++节点/话题/Launch模板、运动控制、传感器编程 → 论文通信层代码模板 |
| C | PPT课件(12章) | 配合B | 教学课件 | ⭐⭐ | 架构图可作论文插图、快速浏览概念 |
| D | `ros2bookcode-master` | 鱼香ROS | 代码骨架 | ⭐ | 仅ch1-2有示例，大部分为空 → 不如直接看B站视频 |

### 资料A (SAD Book) 与论文模块对应
| 论文模块 | 书中章节 | 关键文件 | 用法 |
|----------|---------|---------|------|
| 模块一（建模） | ch2 运动学 | `src/ch2/motion.cc` | 引用运动学递推公式 |
| 模块二（粒子滤波） | ch3 ESKF + ch6 似然场 + ch10 融合定位 | `eskf.hpp`、`likelihood_field.cc`、`fusion.h` | ESKF作baseline；似然场代码迁移到粒子滤波LiDAR权重 |
| 模块三（地图） | ch6 占据栅格 | `occupancy_map.cc` | 地图数据结构参考 |
| 模块四（多车协同） | ch4 图优化 + g2o自定义边 | `gins_pre_integ.h`、`g2o_types.cc` | 因子图已降为扩展研究，仅第三阶段参考 |
| 通用 | ch3 UTM转换 | `utm_convert.cc` | GPS经纬度→平面坐标 ✅可直接复用 |

### ⚠️ 论文核心缺口（所有资料均未覆盖）
- GPS传感器Gazebo仿真配置 → 需 `hector_gazebo_plugins`（已用原生插件替代）
- 粒子滤波完整实现 → 需从零编写（可参考AMCL+ESKF）
- 多车相对观测（UWB/AprilTag/LiDAR检测优先级方案）→ 需自行设计
- 激光似然场模型 → 参考 `likelihood_field.cc` 迁移
- 课程和书籍均无GPS章节 → 参考 `akm_ws/gps_to_map_converter.cpp`

### 完整引用分析 → [论文资料引用分析.xlsx](C:\Users\zhaipeng\Desktop\论文资料引用分析.xlsx)

## 系统架构（来自技术文档 + 2026-08-26 调整）
### 模块一：车辆建模与仿真（详见模块一技术文档，调整中保留不变）
**运动学模型**：阿克曼转向，状态量 [x, y, θ, v]，控制量 [a, δ]
$$\dot{x} = v \cos\theta,\ \dot{y} = v \sin\theta,\ \dot{\theta} = \frac{v}{L} \tan\delta,\ \dot{v} = a$$

**TF 树**（代码实际）：`map → odom → base_footprint → base_link`（后轴中心），静态 TF 到各传感器：
- `base_link → imu_link`（底盘重心上方）
- `base_link → lidar_support_link → lidar_link`（车顶中心，360°，含支架）
- `base_link → camera_link → camera_optical_link`（前挡风玻璃中央，含光学坐标系）
- `base_link → gps_link`（车顶后方）
- `base_link → chassis_link`（底盘车架）
- `base_link → left_steering_link → front_left_wheel` / `right_steering_link → front_right_wheel`
- `base_link → rear_left_wheel` / `rear_right_wheel`

**传感器插件**（代码实际，ROS2 Gazebo 原生插件）：
| 传感器 | Gazebo 插件 | 话题 | 备注 |
|--------|-------------|------|------|
| IMU | `libgazebo_ros_imu_sensor` | `/imu` (sensor_msgs/Imu) | 100Hz，六轴高斯噪声 |
| LiDAR | `libgazebo_ros_ray_sensor` | `/scan` (sensor_msgs/LaserScan) | 360°, 50m, 10Hz |
| Camera | `libgazebo_ros_camera`（depth 模式） | `/camera_sensor/image_raw` + `/camera_sensor/depth/image_raw` + `/camera_sensor/points` | 800×600, FOV≈86° |
| GPS | `libgazebo_ros_gps_sensor` | `/gps/fix` (sensor_msgs/NavSatFix) | 1Hz，支持 0.0（无噪声对照）/0.5/2.0/5.0m 档位，默认 2.0m |

> **注意**：技术文档中 GPS 写的 `hector_gazebo_plugins` 是 ROS1 插件，ROS2 Humble 中不可用，已替换为原生 `libgazebo_ros_gps_sensor`。Camera 使用 depth 模式输出深度图+点云，而非技术文档中的仅 RGB。

**控制器 — Pure Pursuit**（已实现）：
- 动态预瞄距离：$L_d = clamp(L_0 + k|v|, L_{min}, L_{max})$
- 曲率：$\kappa=2y/(x^2+y^2)$；转角：$\delta=\arctan(L\kappa)$，限幅 ±0.5236rad
- 输入 `/reference_path` (`nav_msgs/Path`) + `/odom` (`nav_msgs/Odometry`)
- 输出 `/cmd_vel`（`angular.z` 为目标前轮转角）、`/lookahead_point` 和 `/executed_path`
- 仅前进，不原地旋转；距终点 0.6m 开始减速，0.15m 内停车

### 模块二：粒子滤波多传感器融合（2026-08-26 调整后）
- 状态向量：[x, y, θ, v]
- 粒子滤波作为融合框架，各传感器通过**不同观测模型参与权重更新**（不直接全部进入状态）
- 预测：IMU + 运动学模型
- 更新：GPS观测模型（多档误差 0.5m/2m/5m）+ LiDAR（激光似然场模型，地图约束）+ Camera（辅助约束：相对定位/航向修正，非主要定位源）
- 重采样：低方差重采样，Neff < N/2 触发

### 模块三：0.05m栅格地图（2026-08-26 调整后）
- **已知环境栅格地图**（不使用SLAM，不做在线建图）
- 地图来源：Gazebo环境生成 / CAD地图转换 / 离线地图
- resolution = 0.05，nav_msgs/OccupancyGrid（0空闲/100障碍/-1未知），通过 map_server 发布 /map
- 新增激光似然场模型：LaserScan → 地图匹配 → 距离计算 → 粒子权重更新

### 模块四：多车协同定位（2026-08-26 调整为三级方案）
- **第一阶段（状态共享）**：命名空间隔离(veh1/, veh2/, veh3/)，广播 vehicle_id/pose/velocity/covariance/timestamp
- **第二阶段（相对约束协同定位，论文重点）**：车辆间距离/角度观测，来源优先级 UWB > AprilTag > LiDAR车辆检测；约束 Z_ij = X_j - X_i 加入粒子滤波权重更新
- **第三阶段（因子图优化，扩展）**：作为后续研究，不作为论文主体

### 给Claude Code的代码约束
- C++核心算法，Python辅助脚本
- TF树：map → odom → base_footprint → base_link → sensor_link
- 状态向量：[x, y, θ, v]，低方差重采样
- 地图：nav_msgs/OccupancyGrid，0.05分辨率，**已知先验地图 + 似然场模型（禁止引入SLAM在线建图）**
- 命名空间隔离：veh1/, veh2/, veh3/
- Camera 仅辅助观测，禁止扩展为 VIO/视觉SLAM

## 开发里程碑（12周）
| 阶段 | 时间 | 内容 |
|------|------|------|
| Phase 1 | 第1-2周 | 仿真环境+单车建模+传感器数据流验证 |
| Phase 2 | 第3-5周 | 已知0.05m栅格地图+单车粒子滤波(低成本GPS+IMU+LiDAR似然场) |
| Phase 3 | 第6-8周 | 多车协同机制+相对观测(UWB/AprilTag/LiDAR检测)+协同粒子滤波 |
| Phase 4 | 第9-12周 | 系统联调+GPS多档误差场景验证+论文撰写 |

## 关键决策记录
| 日期 | 决策 | 原因 |
|------|------|------|
| 2026-07-01 | 创建 CLAUDE.md | 论文长对话的上下文管理 |
| 2026-07-01 | 论文题目确定：基于粒子滤波的北斗多源融合多车协同定位研究 | 导师/个人研究方向 |
| 2026-07-01 | 核心算法选择粒子滤波 | 技术文档指定，适合非线性非高斯系统 |
| 2026-07-01 | 编程语言：C++（核心算法）+ Python（仅launch/辅助脚本） | 实时性要求，技术文档明确指定 |
| 2026-07-01 | 完成4份书籍资料分析 | 高翔SAD Book是模块二/四最核心参考；确认GPS/粒子滤波/PCL聚类为缺口 |
| 2026-07-01 | 不盲从参考材料，批判性筛选 | 用户明确要求——所有参考对照论文需求使用 |
| 2026-07-09 | 模块一车辆模型完成（URDF/XACRO + Gazebo插件） | 使用 Gazebo Classic 原生 ackermann 插件，不依赖 ros2_control |
| 2026-07-09 | 删除 ros2_control.xacro + ros2_controller.yaml | 确认用 Gazebo 原生方案，ros2_control 为死代码 |
| 2026-07-09 | LiDAR link 从 laser_link 重命名为 lidar_link | 与技术文档统一命名 |
| 2026-07-09 | GPS 插件用 libgazebo_ros_gps_sensor 替代 hector_gazebo_plugins | hector 是 ROS1 插件，ROS2 不可用 |
| 2026-08-24 | Phase 0 环境验证通过；新增 joint_state_publisher 插件修复车轮/转向动态 TF；恢复 xacro_no_xmldecl.sh 执行权限 | gazebo_ros_ackermann_drive 不发布 /joint_states，TF 树需完整 |
| 2026-08-26 | **研究方案全面调整**（依据桌面 `计划.doc`）：确立"不使用SLAM"原则；GPS改低成本多档误差模型(0.5m/2m/5m)；Camera降为辅助观测；删除Cartographer/Gmapping/VIO，改用已知栅格地图+激光似然场；模块四改三级方案，因子图降为扩展研究 | 原方案研究范围过大、技术路线冲突（详见上文"研究方案调整说明"） |
| 2026-08-28 | 完成 C++ Pure Pursuit 路径跟踪闭环 | 保持目标前轮转角接口，采用动态预瞄、路径裁剪/插值和终点减速，组合路径 Gazebo 验收通过 |
| 2026-09-02 | 修复车身几何布局：车身箱体（visual+collision+质心）沿 x 轴前移 0.2m，覆盖 x∈[-0.1,+0.5]（后悬/前悬各 0.1）；修复 chassis_xacro 宏忽略 xyz 参数的 bug；清理 install 中残留的 .rej 坏链接 | 原车身箱体以后轴中心为几何中心，导致后轮位于车身中部、前轮悬于车身前端之外（"车轮不在车上"）；base_link 坐标系原点（后轴中心）保持不变，运动学/传感器安装位置不受影响 |
| 2026-09-02 | 新增外观装饰 `body_decor.urdf.xacro`：皮卡风格（座舱+挡风/后窗/侧窗+车顶+前后保险杠+格栅+大灯/尾灯+红色装饰条+后视镜+四轮轮毂盖），实验室白配色；装饰均为无碰撞无质量的纯 visual 连杆（body_decor_link + 4 个轮毂连杆），已 colcon 重建并 Gazebo 验收 | 用户反馈原造型"像火柴盒太朴素"；纯视觉改动，物理/运动学/传感器安装位置零影响 |
| 2026-09-02 | 两个新包（pure_pursuit_controller/single_vehicle_localization）完成代码审查并修复：地图发布器改为从 `test_field.yaml` 读取分辨率/原点/占据阈值（原硬编码，yaml 为死配置）、PGM 头部/像素解析防崩溃并补错误日志；粒子滤波节点 `command_timeout`/`max_steer` 参数化（原魔法数字）；`localization.yaml` 正式接入 launch 生效；清理 launch 死变量。4/4 单元测试通过 + 地图发布器无 Gazebo 冒烟验证（占据值与 PGM 像素统计一致） | 用户要求补做新包代码审查；修复均为健壮性/可维护性问题，不改变定位行为 |

## 项目结构
```
ros2/                              ← colcon workspace 根目录
├── CLAUDE.md                      ← 本文件
├── src/
│   └── multi_vehicle_coord/       ← 论文多车协调模块组
│       ├── veh_model_description/ ← ★ 模块一：车辆模型描述包
│       │   ├── CMakeLists.txt
│       │   ├── package.xml
│       │   ├── launch/
│       │   │   ├── display.launch.py      ← RViz 可视化（不启动 Gazebo）
│       │   │   └── gazebo_sim.launch.py   ← Gazebo 仿真全流程（world/gps_noise 可选）
│       │   ├── maps/                      ← ★ 已知先验栅格地图（resolution=0.05m）
│       │   │   ├── test_field.pgm
│       │   │   └── test_field.yaml
│       │   ├── rviz/display.rviz
│       │   ├── scripts/xacro_no_xmldecl.sh ← XACRO 辅助脚本
│       │   ├── urdf/veh/
│       │   │   ├── complete_vehicle.urdf.xacro  ← ★ 主入口（含参数一览表）
│       │   │   ├── basecar.urdf.xacro           ← 车身底盘
│       │   │   ├── commoncar_inertia.xacro      ← 惯性宏
│       │   │   ├── body_decor.urdf.xacro        ← 纯视觉外观装饰（无碰撞无质量）
│       │   │   ├── actuator_car/                 ← 执行器（底盘/转向/车轮）
│       │   │   ├── sensor_car/                   ← 传感器 link（IMU/LiDAR/Camera/GPS）
│       │   │   └── pluginscar/                   ← Gazebo 插件（驱动+传感器）
│       │   └── world/
│       │       ├── empty.world            ← 空场景
│       │       └── test_field.world       ← 非对称试验场（单车定位默认场景）
│       ├── pure_pursuit_controller/ ← ★ 模块一：C++ 路径跟踪控制器
│       │   ├── include/             ← 运动学与路径处理核心
│       │   ├── src/                 ← Pure Pursuit ROS 2 节点
│       │   ├── scripts/             ← 三类演示路径发布器
│       │   └── launch/              ← Gazebo + 控制器 + RViz 一键启动
│       └── single_vehicle_localization/ ← ★ 模块二：单车粒子滤波定位
│           ├── include/             ← particle_filter_core / likelihood_field 核心
│           ├── src/                 ← gps_to_local / known_map_publisher / particle_filter_node
│           ├── config/localization.yaml
│           ├── launch/localization_demo.launch.py ← 一键定位演示
│           └── test/                ← PF 核心/似然场定向测试
└── build/ install/ log/           ← colcon 产物
```

## 工作偏好
- 回复语言：中文
- 修改代码/文件前：**必须先确认，不要直接修改**
- 编程语言：**C++（核心算法）** + Python（仅 launch/辅助脚本）
- 代码注释语言：中文
- ROS2 版本：Humble（与刘相权书和鱼香ROS课程一致）
- 不盲从参考材料：优先使用论文技术文档作为权威来源，其余材料对照论文需求批判筛选
- **研究原则：不使用SLAM**（不引入在线建图，地图为已知先验）

## 学习资源
| 资源 | 位置 | 用途 |
|------|------|------|
| 讲义（4份详解版 .docx） | 桌面 `讲义_第X部分_*_详解版.docx` | ROS2零基础→论文四模块的完整学习路径 |
| 课程学习指南 | 桌面 `ROS2课程学习指南_论文配套.md` | 171集→24集必看C++视频的筛选+讲义索引 |
| 论文资料引用分析 | 桌面 `论文资料引用分析.xlsx` | 4份书籍资料×论文4模块的引用映射+代码文件索引 |
| 研究方案调整说明 | 桌面 `计划.doc` | 2026-08-26 技术路线调整依据，已整合入本文件 |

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
