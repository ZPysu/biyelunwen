# S3E 真实数据回放检查点（2026-09-19）

本文件是中断恢复记录，不是阶段验收或论文实验结论。已批准的任务采用 S3E_Square_3 单序列、固定种子、每轴 2.0 m GNSS 噪声一次回放；尚未运行回放。

## 已完成

- 官方数据的 metadata.yaml 和 alpha_gt.txt、bob_gt.txt、carol_gt.txt 已下载到 /home/zhaipeng/datasets/S3E/S3Ev2/S3E_Square_3/，不在 Git 仓库内。
- 已按[官方 UWB 字段说明](https://pengyu-team.github.io/S3E/)确认发送节点 ID、两条车间距离和时间戳字段。数据来源：[S3E_Square_3](https://huggingface.co/datasets/PengYu-Team/S3E/tree/main/S3Ev2/S3E_Square_3)。
- single_vehicle_localization 新增事件提取脚本、三车 C++ PF/EKF 独立与协同离线回放程序、真值对齐指标脚本；现有单车 ROS 接口未改。veh1/veh2/veh3 对应 Alpha/Bob/Carol；目前仅是离线数据映射，尚非三车 ROS 节点分布式部署。
- 仅编译 single_vehicle_localization 包一次，成功。新脚本和回放尚未用完整数据运行，不能认定定位或 UWB 协同已验证。

## 下载暂停状态

已主动停止下载进程。以下文件是未完成的连续字节前缀，不能直接作为 SQLite bag 使用：

| 文件 | 已保存字节 | 对应原文件起始偏移 |
|---|---:|---:|
| S3E_Square_3.db3 | 4,312,387,584 | 0 |
| S3E_Square_3.part2 | 683,667,456 | 4,257,110,016 |
| S3E_Square_3.part3 | 568,524,800 | 6,385,665,024 |

官方完整 bag 大小为 8,514,220,032 字节；下载响应的 x-repo-commit 为 dd2d0dccb95985468800ed858a5418005ce75cd3，x-linked-etag 为 f9e30d453b1d97bdd5928bff32e86cacfd356de468a0b5a5e759d03efcf19295。续传只需补充 part2 的原文件偏移 4,940,777,472–6,385,665,023 和 part3 的 6,954,189,824–8,514,220,031；下载到新尾段文件后按顺序追加，避免覆盖现有前缀。两个完整分段都应为 2,128,555,008 字节。合并时仅取第一文件的前 4,257,110,016 字节，再接 part2、part3；先核对完整大小和 SHA-256 与上述 x-linked-etag，通过后再替换目标 db3。所有操作限定在上述数据目录。

## 恢复后的工作

1. 完成、合并并校验 bag；用 ros2 bag info 检查可读性，确认 UWB 节点 ID、时间戳和三车真值重叠。
2. 在 ROS2 Humble 环境下运行 scripts/s3e_extract.py 生成 events.csv 和来源清单；根据清单中的三个 UWB 节点 ID，运行已编译的 s3e_replay 一次。程序将 100 Hz RTK-GNSS 降采样至约 1 Hz，以种子 20260919 生成每轴标准差 2.0 m 的同一份代理观测，并保存实际加噪样本。
3. 运行 scripts/s3e_metrics.py 对齐真值，检查三车 PF/EKF 独立与协同轨迹、误差和有效样本。若首次运行暴露直接阻止功能的问题，只修复直接原因并做必要重跑，不扩展成多噪声、多种子实验。
4. 根据实际结果更新 CLAUDE.md 和本文件。S3E 室外真值来自 RTK/GNSS-INS 后处理，速度也来自 GNSS/INS；本次结果不能证明低成本硬件的独立实测精度。三维点云未接入二维已知地图，离线回放也不代表 Gazebo 多车闭环控制。

仓库原有未提交修改：REFERENCE_MATERIALS.md、RESEARCH_REFERENCE_SUMMARY.md。本次工作没有覆盖它们。
