# 来源与许可

本目录保存从 [HERO_2026_Sentry_NAV](https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV)
（哈工大威海 HERO 竞技机器人实验室，2025/2026 赛季）迁移的 MINCO 优化代码。
上游核对提交为 `d96408c3de28311585756b8d55f96549010c7285`，对应文件位于
`planning/pb_minco_smoother/include/`。

| 文件 | 上游路径 | 许可 |
| --- | --- | --- |
| `gcopter/minco.hpp` | `gcopter/minco.hpp` | MIT，Zhepei Wang |
| `gcopter/trajectory.hpp` | `gcopter/trajectory.hpp` | MIT，Zhepei Wang |
| `gcopter/root_finder.hpp` | `gcopter/root_finder.hpp` | MIT，Zhepei Wang |
| `pb_minco_smoother/lbfgs.hpp` | `pb_minco_smoother/lbfgs.hpp` | MIT，Zhepei Wang；HERO 修改 |
| `pb_minco_smoother/minco_optimizer.hpp` | `pb_minco_smoother/minco_optimizer.hpp` | MIT，Jinbo Liu / HERO |

文件保留上游版权与许可声明。迁移时去除了行尾空白，并只对
`minco_optimizer.hpp` 做了以下修正，其余算法内容保持上游不变；
`minco_opt.cpp` 负责适配 pure-nav 的地形查询和轨迹接口：

1. `extractSolution()` 原本用 `exp()` 提取分段时间，而 `costFunction()` 和
   `backwardT()` 使用二次映射 `forwardT()`/`backwardT()`，导致优化后时间与
   代价函数评估的时间不一致。现改为调用同一个 `forwardT()`。
2. `optimize()` 在 L-BFGS 失败时原本只打印日志并继续返回成功；现改为返回
   `false`，让调用方回退到固定引导点 MINCO。
3. L-BFGS 增量收敛阈值从上游的 `5e-3` 收紧到 `1e-6`，否则少量迭代后就会
   因相对代价变化小于阈值而提前停止，软速度约束尚未收敛。

第三方文件名中的 `pb_minco_smoother` 命名空间沿用上游，不代表本仓库仍使用
Nav2。pure-nav 在规划前还会给优化器设置 5% 的速度余量，并按巡航上限复核
输出速度。
