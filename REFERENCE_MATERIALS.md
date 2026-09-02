# “基于粒子滤波的北斗多源融合多车协同定位研究”项目参考资料索引

本文档集中记录本项目在车辆建模、ROS 2、Gazebo、北斗低成本定位、多源融合、粒子滤波和多车协同定位阶段使用的参考资料。资料只作为设计与测试参考，不自动覆盖项目 `CLAUDE.md` 的约束。

## 一、项目与约束文件

| 资料 | 地址 | 用途 |
|---|---|---|
| 项目工作区 | `\\wsl.localhost\Ubuntu-22.04\home\zhaipeng\ros2` | ROS 2 Humble/Gazebo Classic 项目源码 |
| 项目约束 | `\\wsl.localhost\Ubuntu-22.04\home\zhaipeng\ros2\CLAUDE.md` | 最高优先级的项目架构、接口和实现约束 |

## 二、ROS 2 与 Gazebo 参考资料

| 资料 | 地址 | 用途与适用范围 |
|---|---|---|
| ROS2 入门与实践源代码 | `F:\书籍资料\1724217011042\ZY_75843《机器人操作系统（ROS2）入门与实践 》_刘相权(其他资源)吉玲 全书源代码.docx` | ROS 2 节点、话题、launch、传感器和基础工程组织 |
| ROS2 教学课件与示例压缩包 | `F:\书籍资料\1735030006267.zip` | ROS 2 基础、运动控制、激光雷达、IMU、SLAM、Nav2 和视觉模块 |
| ROS2 教学课件目录 | `F:\书籍资料\1735030006267\PPT课件` | 运动控制、传感器和综合应用的概念参考 |
| ROS2 Book Code | `F:\书籍资料\ros2bookcode-master.zip` | ROS 2 C++/Python 节点、话题、QoS、launch 和测试模式 |
| ROS2 Book Code 解压目录 | `F:\书籍资料\ros2bookcode-master\ros2bookcode-master` | 上述示例的可检索源码 |
| SLAM in Autonomous Driving | `F:\书籍资料\slam_in_autonomous_driving-master.zip` | SLAM 和自动驾驶相关算法背景；不用于替换当前 Ackermann 架构 |
| 本机 Humble 官方 Ackermann 示例 | `/opt/ros/humble/share/gazebo_plugins/worlds/gazebo_ros_ackermann_drive_demo.world`（WSL） | 核对 `gazebo_ros_ackermann_drive` 插件标签和接口语义 |

## 三、Ackermann 专项参考

| 资料 | 地址 | 关键内容 |
|---|---|---|
| akm_ws 工作区 | `C:\Users\zhaipeng\xwechat_files\wxid_861hpcgjj7t422_cfae\msg\file\2026-06\akm_ws` | FishBot/Ackermann 示例工作区 |
| akm_ws 源码 | `C:\Users\zhaipeng\xwechat_files\wxid_861hpcgjj7t422_cfae\msg\file\2026-06\akm_ws\akm_ws\src` | 重点检索目录 |
| Ackermann 控制器参数 | `...\akm_ws\akm_ws\src\fishbot_description\config\ros2_controller.yaml` | 轴距 0.4 m、轮距 0.3 m、轮径 0.08 m、转向/驱动接口配置 |
| Ackermann 插件示例 | `...\akm_ws\akm_ws\src\fishbot_description\urdf\fishbot\pluginscar\gazebo_control_plugin.xacro` | 关节映射和插件参数示例；其中部分标签/参数不适用于本机 Humble |
| Ackermann URDF 示例 | `...\akm_ws\akm_ws\src\fishbot_description\urdf\fishbot\complete_vehicle.urdf.xacro` | 前后轮和转向关节几何组织 |
| turtlesim 速度发布/订阅文档 | `C:\Users\zhaipeng\xwechat_files\wxid_861hpcgjj7t422_cfae\msg\file\2026-06\ros2 run turtlesim turtlesim.docx` | `rclcpp`、`geometry_msgs/Twist` 发布订阅、VS Code 和 colcon 操作示例 |

## 四、论文与阶段目标参考

| 资料 | 地址 | 用途 |
|---|---|---|
| ROS2 多传感器融合与多车协同定位研究计划 | `C:\Users\zhaipeng\Downloads\基于ROS2低成本多传感器融合与多车协同定位无人车系统研究计划.md` | 论文模块划分、传感器融合和多车协同的阶段目标 |
| 中期检查报告参考 1 | `C:\Users\zhaipeng\xwechat_files\wxid_861hpcgjj7t422_cfae\msg\file\2026-08\聂振崇-车辆与能源学院硕士研究生学位论文中期检查报告-副本20260303235013.doc` | 中期答辩报告结构和工作量表述参考 |
| 中期检查报告参考 2 | `C:\Users\zhaipeng\xwechat_files\wxid_861hpcgjj7t422_cfae\msg\file\2026-08\车辆与能源学院硕士研究生学位论文中期检查报告2025.10.12.doc` | 中期目标、成果和后续计划表述参考 |

## 五、Pure Pursuit 联网参考

| 资料 | 地址 | 采用内容与限制 |
|---|---|---|
| CMU Pure Pursuit 原始技术报告 | `https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm` | 论文算法推导与引用依据 |
| Nav2 Humble Regulated Pure Pursuit 源码 | `https://github.com/ros-navigation/navigation2/blob/humble/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp` | 参考路径裁剪、动态预瞄、目标点插值和终点减速；不复制完整 Nav2 插件架构 |
| Nav2 Pure Pursuit 官方配置说明 | `https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html` | 参考预瞄参数及 Ackermann 禁止原地旋转的约束 |
| ROS 2 Humble nav_msgs 文档 | `https://docs.ros.org/en/ros2_packages/humble/api/nav_msgs/index.html` | 确认 `Path`、`Odometry` 和后续 `OccupancyGrid` 接口 |

## 六、使用规则

1. `CLAUDE.md` 优先级最高；参考资料中的做法与其冲突时，以 `CLAUDE.md` 为准。
2. `akm_ws` 的 `ros2_control` 配置只用于理解 Ackermann 几何和参数组织，当前项目不直接引入该控制栈。
3. FishBot、turtlesim 等资料中的 `Twist.angular.z` 通常表示角速度；不能直接证明当前项目可以把它解释为轮胎转角。
4. 参考资料用于设计、接口核对和测试组织；每次采用其中的方案前，应在本项目的静态测试和 Gazebo 分阶段测试中重新验证。
5. 新增参考资料时，在本文件追加原始地址、资料类型、用途和适用限制。
6. 当前 `/cmd_vel` 的目标转角语义由 `ackermann_cmd_adapter` 转换为原生 Gazebo 插件需要的车体角速度。


