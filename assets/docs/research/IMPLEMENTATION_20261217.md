# 20261217 计划实施与验证

本次完成四项工作：仿真目录整理、HWSentryNav 动态障碍借鉴与接入、按问题驱动
重组导航教学文档、自瞄弹道拦截与发射许可建议。三项代码工作分别落在独立分支，
没有把尚未同时验收的分支自动合并。本报告记录交付位置、验证结果和已知边界。

## 分支与提交

| 计划项 | 分支 | 提交 | 主要内容 |
| --- | --- | --- | --- |
| 1. 整理仿真代码 | `feat/sentry-nav-migration` | `a833f5e` | 按后端、适配桥、共享构造拆分 `src/simulation` |
| 2. 学习 HWSentryNav | `feat/hwsentrynav-dynamic-obstacles` | `c24ad74` | 航迹身份/确认、卡尔曼跟踪、时间索引动态预测与局部避障 |
| 3. 整理文档 | 同上 | `856dc4c` | 问题驱动的导航入门指南，保留每章数学建模 |
| 4. 自瞄开发 | `feat/autoaim-ballistics` | `2b60de0` | 无阻力弹道拦截、飞行时间与发射许可建议 |

`feat/autoaim-ballistics` 基于完成第 2、3 项后的导航分支创建，因此包含前置成果；
未做跨分支合并，避免把自瞄验证与导航动态障碍验证混成一个不可审计的大提交。
最终工作区在 `feat/autoaim-ballistics`，未推送到远端。

## 1. 整理仿真代码

仿真目录从平铺文件改为：

```text
src/simulation/
  simulation.hpp / factory.cpp  # 公共入口
  backends/gazebo_sim/          # Gazebo Sim 与物理控制、扫描/地形真值
  backends/gazebo_classic/      # Gazebo Classic
  backends/ignition/            # Ignition
  backends/mujoco/              # MuJoCo
  bridge/                       # 导航位姿、卡滞恢复、自瞄闭环适配
  common/                       # 多后端共享数据构造
  cmake/                        # 后端探测与开关
  test/                         # 仿真合同/脚本测试
```

同步更新了应用与 UI 的包含路径、CMake 源文件列表、API 生成器路径和文档链接。
下游只通过 `simulation/...` 公共路径包含头文件，后端内部实现不再被当作公共入口。

验证：`bash scripts/autoBuild.sh project` 通过；仿真相关 CTest 13/13 通过；
`python3 scripts/docs/testDocs.py` 通过。

## 2. HWSentryNav 借鉴：动态障碍数据真正进入规划

详细对照与数值边界见
[HWSentryNav 动态障碍设计借鉴与接入](HWSENTRYNAV_DYNAMIC_OBSTACLES_20261217.md)。

核心变化不是替换一个检测算法，而是补上感知层与规划层之间缺失的**时间轴合同**：

1. `DynamicObstacle` 增加 `track_id` 与 `confirmed`，旧设备回调仍可直接构造；
2. 默认跟踪器用最小代价指派关联、六维位置/速度卡尔曼滤波、航迹确认和丢失保留，
   并在速度回落后退出运动预测，避免把贴墙局部表面误当作持续目标；
3. 新增 `nav_common/dynamic_forecast.hpp`，把跟踪结果展开为当前帧与未来帧，
   未确认目标静态保底、已确认目标外推，实际覆盖受 `valid_until_ns` 截断；
4. 局部规划搜索按名义到达时刻查询预测，引导/轨迹按各自采样时刻复核，原地保持
   仍保留整个有效期限；预测缺失、过期或任一时间点碰撞时停止发布路径。

这样，障碍如果会在车体到达前离开路线，规划可以穿过其后方；目标恰好在到达时刻
占住终点时仍会拒绝。**没有**迁移全局点云差分、形状足迹和逐 MPC stage 软代价，
这些仍需要新的数据合同和验证。

验证：`bash scripts/autoBuild.sh project --tests` 通过；完整 CTest 80/80 通过。
过程中 `gazebosim_navigation_recovery` 暴露了贴墙时静态局部簇缓慢漂移导致脱困被
误阻挡的问题，通过“低于速度门限立即退出预测、连续低于门限后删除航迹”修复，
该用例随后通过。这个回归说明动态层必须坚持“静态几何归地图，动态层只对已确认
运动负责”。

## 3. 导航文档按问题驱动重整

新增[导航入门指南](../navigation/NAVIGATION_TUTORIAL.md)，参考 HWSentryNav 的
章节组织，把导航拆成“我在哪、周围有什么、怎么走、怎么走稳、出错了怎么办、
跨地形”六个问题。每章固定保留：

- 这一章解决什么问题；
- 怎么想这个问题；
- 数学建模：状态、观测、坐标、时间、估计、优化和约束；
- 需要了解的关键知识点；
- 本仓库的体现与源码/专题链接。

门户阅读路径、导航总览、README 快速链接和 `learning/INTRODUCTION.md` 同步加入
该指南；现有专题页没有被替换，仍作为数学和接口的深入阅读。指南中的公式覆盖
SE(3) 坐标链、LIO 预测/更新、log-odds 占据、ESDF、动态预测时间轴、图搜索、
MINCO 代价、PID/MPC、命令有效期、安全/活性与地形能力不等式。

验证：`python3 scripts/buildDocs.py` 重新生成离线门户；
`python3 scripts/docs/testDocs.py` 通过（算法页总数更新为 31，包含新增弹道云台页）。

## 4. 自瞄：弹道拦截与发射许可

详细模型、参数和验证限制见
[自瞄弹道拦截与发射许可接入](AUTOAIM_BALLISTICS_20261217.md)与
[弹道云台算法页](../autoaim-algorithms/GIMBAL_BALLISTIC.md)。

新增位置模式算法 `gimbal_ballistic`：

- 用目标预测序列求无阻力、恒定重力下的低弧飞行时间，输出拦截 yaw/pitch；
- 请求覆盖发射延迟与最大飞行时间的 10 ms 预测网格（最多 201 点、2 s）；
- 输出 `flight_time_s` 和 `fire_authorized`；后者综合目标/反馈年龄、准误差、
  预测覆盖与命中时刻，缺失任一条件即撤销；
- 弹道求解失败时回退到几何视线角度继续跟随，但不授权发射；
- 配置、工厂校验、Web 参数页、自瞄快照/页面、算法文档和索引同步接入。

本产品是位置模式、建议位，不包括扳机协议、PID/MPC 速度环弹道、空气阻力、
移动底盘未来运动、枪口随动、连发/弹药状态和实弹命中率验收。

验证：`bash scripts/autoBuild.sh project --tests` 通过；完整 CTest 80/80 通过；
`autoaim_gimbal_control`、`ui_snapshot`、`ui_parameters` 等专项用例通过。

## 5. 统一验证命令

```bash
git switch feat/autoaim-ballistics
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
export PATH="$(python3 -c 'import pypandoc, pathlib; print(pathlib.Path(pypandoc.get_pandoc_path()).parent)'):$PATH"
python3 scripts/generateApiManual.py
python3 scripts/buildDocs.py
python3 scripts/docs/testDocs.py
```

本机 2026-12-17 的 Release 构建结果：

- 完整项目构建和带测试构建通过；
- 完整 CTest 80/80 通过（含 Gazebo Sim、MuJoCo、自瞄、Web 参数和文档检查）；
- 新增文档生成与结构测试通过；
- 未验证项：实车 LIO/底盘/云台硬件、真实动态目标运动、实弹弹道与发射延迟、
  实机枪口外参；NeuPAN CPU 环境未安装，因此其用例未注册。

## 6. 仍待继续

- 动态障碍：全局静态地图差分的动态点提取、形状足迹、逐 MPC stage 软代价、
  预测不确定度与概率安全约束；
- 自瞄：把拦截解送入 PID/MPC 每个控制时刻的参考、枪口随动模型、发射/弹药状态
  机和命中反馈；
- 工程：真实硬件上的参数标定、时间同步、驱动看门狗与真值对照录像；
- 仿真：加入可移动目标车的导航场景，验证动态跟踪、时间轴规划与恢复链的联合
  闭环，而不是只用确定性规划单测。
