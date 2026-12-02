# RoboMaster 自瞄相关开源整理

整理日期：2026-11-28。以公开仓库、ROS 包索引与 RoboMaster 论坛文章为依据，
供 `src/auto_aim` 模块算法选型与接口对标参考；列表不构成任何仓库的复刻承诺，
各项目许可证、活跃度与可用性以原仓库为准。

## 1. 完整视觉 / 自瞄框架

| 项目 | 定位 | 技术栈 | 来源 |
| --- | --- | --- | --- |
| rm_vision 包族 | 完整自瞄链路（检测→跟踪→解算→云台） | ROS 2 / OpenCV | [rm_vision 总览](https://index.rosdabbler.com/r/rm_vision/#humble)、[rm_auto_aim](https://index.rosdabbler.com/r/rm_auto_aim/#github) |
| RoboMaster OSS | 多校共建、面向 RoboMaster 的机器人开源软件框架 | ROS 2 | [论坛介绍](https://bbs.robomaster.com/article/23156) |
| PlugYourRM | 可插拔自瞄跟踪器仿真系统，便于算法替换对比 | 仿真 | [GitHub](https://github.com/Jacob123-p/PlugYourRM) |
| SHtech_auto_aim | 完整自瞄方案 | OpenCV | [GitHub](https://github.com/Astra-Whale/SHtech_auto_aim) |

## 2. 检测 / 视觉库

| 项目 | 定位 | 技术栈 | 来源 |
| --- | --- | --- | --- |
| rmcv | 只依赖 OpenCV 的 RoboMaster 机器视觉库，装甲板检测常用件 | OpenCV | [GitHub](https://github.com/deemoe404/rmcv) |
| simple_aim | 基于 OpenCV 传统视觉的自瞄教学项目 | OpenCV 传统 | [仓库](https://gitcode.com/seu-cx-solaris/simple_aim/tree/main) |
| radar_vision | 视觉检测方案 | OpenCV | [GitHub](https://github.com/Camellia-vc/radar_vision) |
| FYT2024_vision | 中南大学 FYT 战队 24 赛季视觉项目 | — | [GitHub](https://github.com/HYL0924/FYT2024_vision) |
| PFA_radar-2025 | 厦理 PFA 2025 雷达项目 | — | [GitHub](https://github.com/Y-Tomorrow/PFA_radar-2025) |
| RM2025 Radar Algorithm | 港科大赛季雷达算法 | — | [GitHub](https://github.com/hkustenterprize/RM2025-Radar-Algorithm) |
| NNdeployment | 视觉模型统一部署库与识别模型开源 | 深度学习部署 | [论坛文章](https://bbs.robomaster.com/article/1942761) |

## 3. 跟踪 / 弹道解算 / 云台控制

| 项目 | 定位 | 来源 |
| --- | --- | --- |
| armor_tracker | 装甲板跟踪与运动预测（rm_vision 族） | [ROS 包](https://index.rosdabbler.com/p/armor_tracker/) |
| rm_gimbal_controllers | 云台控制器（rm_vision 族） | [ROS 包](https://index.ros.org/p/rm_gimbal_controllers/) |
| WUST-RM/awakening | 武科大整队方案（含视觉/云台链路） | [GitHub](https://github.com/WUST-RM/awakening) |

## 4. 参考 / 教程 / 汇总

| 资源 | 内容 | 来源 |
| --- | --- | --- |
| TJURM 自瞄算法 Wiki | 同济大学自瞄算法文档 | [GitHub Wiki](https://github.com/HHgzs/TJURM-2024/wiki/TJURM%E8%87%AA%E7%9E%84%E7%AE%97%E6%B3%95Wiki) |
| 机甲大师开源列表 | 社区维护的 RoboMaster 开源项目汇总 | [Horton's Blog](https://hortonwen.github.io/posts/robomaster-opensource-list/) |
| 华南师范大学 PIONEER 视觉算法开源 | RM2024 赛季视觉方案 | [论坛文章](https://bbs.robomaster.com/article/9665) |

## 5. 论文 / 技术报告

| 主题 | 内容 | 来源 |
| --- | --- | --- |
| RoboMaster EP 自瞄系统 | 基于 YOLOv5 的自动辅助瞄准系统设计（含状态估计与预测） | [arXiv](https://arxiv.org/html/2312.05055v2) |

## 6. 技术路线对比

| 路线 | 代表项目 | 优点 | 局限 |
| --- | --- | --- | --- |
| OpenCV 传统视觉 | rmcv、simple_aim | 轻量、可解释、无模型训练、易部署到嵌入式 | 依赖灯条颜色/阈值，抗环境光与遮挡弱 |
| 深度学习检测 | NNdeployment、FYT2024_vision | 抗干扰强、可多类别 | 需要标注与训练、推理依赖 GPU/NPU/量化 |
| 状态估计 + 弹道解算 | armor_tracker、rm_gimbal_controllers | 输出平滑、含提前量 | 依赖标定、陀螺仪与运动模型 |

## 7. 与本项目自瞄模块的对应

`src/auto_aim` 当前的 `color_detector / constant_velocity / gimbal` 是纯 C++、
无第三方依赖的原型闭环，数据流 `IDetector → ITracker → IAimSolver` 与上表
完整方案一致。后续接入真实算法时：

- 检测内核可对标 `rmcv` 的灯条拟合（几何约束）或 NNdeployment 的模型部署；
- 跟踪内核可对标 `armor_tracker` 的卡尔曼/扩展卡尔曼预测与关联；
- 解算内核可对标弹道补偿与云台零位标定，补齐 `GimbalState` 缺失的安装平移外参。

## 8. 引用边界

- 以上仅列出搜索确认的公开链接，未逐一核验仓库许可证、代码质量与赛季适用性；
  采用前需按原仓库 README/LICENSE 复核。
- “完整方案”“技术路线”为基于仓库自述的分类，不代表实际性能或比赛成绩。
- 本列表不收录仅存在于教程截图、失效链接或未公开仓库中的项目。
