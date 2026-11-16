# SLAM 配置与调参

程序启动时默认读取上一级 `config/slam.yaml`。更改后重新启动程序即可生效，不需要重新编译。
也可以指定另一份主配置：

```bash
./bin/pure_nav_slam_cli --config /path/to/slam.yaml
```

## 切换算法

只修改 `config/slam.yaml` 的这一项：

```yaml
algorithm: fasterlio  # superlio | pointlio | fasterlio
```

程序根据 `profiles` 自动读取对应文件。选中算法的产品、工厂、参数解析和滤波实现
均保存在 `src/navigation/slam/<算法目录>/native/` 中，应用层不引用具体类。

| 文件 | 用途 |
| --- | --- |
| `config/slam.yaml` | 算法选择、模式、公共参数、各算法参数文件路径 |
| `config/slam/superlio.yaml` | Super-LIO 的滤波与噪声参数 |
| `config/slam/pointlio.yaml` | Point-LIO input-state 的滤波与噪声参数 |
| `config/slam/fasterlio.yaml` | Faster-LIO 的滤波与噪声参数 |

文件路径相对于**主配置文件所在目录**解析，而不是程序启动目录。
因此主配置写 `slam/superlio.yaml`，先验地图可以写 `maps/site.xyz`。
默认主配置路径在构建时定位到仓库的 `config/slam.yaml`；迁移二进制到其他机器时请使用 `--config`。

## 公共参数

| 参数 | 含义 |
| --- | --- |
| `mode` | `mapping` 建图；`localization` 使用先验地图定位 |
| `prior_map` | 可选 XYZ/XYZI 文本地图，定位模式必填；建图模式填写时用作种子地图 |
| `frames.initial_pose.position_m` | base 在地图中的初始位置，三个值，单位 m |
| `frames.initial_pose.orientation_xyzw` | 初始姿态，单位四元数，顺序 x/y/z/w |
| `frames.lidar_in_base` | 雷达在 base/IMU 中的外参，位置和四元数格式同上 |
| `imu.gravity_mps2` | 重力大小，单位 m/s² |
| `imu.max_gap_s` | 允许的最大相邻 IMU 时间间隔，单位 s |
| `map.voxel_size_m` | 地图体素边长，单位 m，至少 0.001 |
| `map.max_points` | 地图体素数量上限，达到后只更新已有体素 |
| `matching.max_distance_m` | 邻域匹配距离及残差上限，单位 m |
| `matching.plane_tolerance_m` | 邻域点偏离拟合平面的容差，单位 m |
| `matching.plane_eigenvalue_ratio` | 最小/次小特征值比上限，范围 (0,1) |
| `matching.min_matches` | 标为 tracking 所需匹配数，至少 6 |
| `state.validity_ms` | tracking 状态在扫描结束后延长的有效期，单位 ms，最大 60000 |

IMU 输入必须已经标定并变换到 base 坐标系；默认零外参只是占位值，实车请填写测量值。
本实现不自动估计初始位姿或进行全局重定位搜索。

## 算法参数

| 参数 | 含义 |
| --- | --- |
| `solver.measurement_variance` | 点面观测噪声方差；越大，单次观测对状态修正的权重通常越低 |
| `solver.initial_covariance` | 初始状态协方差的对角值 |
| `solver.iterations` | Super/Faster 的最大观测迭代次数，范围 1..100 |
| `solver.convergence_epsilon` | Super/Faster 的状态增量收敛阈值 |
| `noise.gyro_variance` | 陀螺过程噪声方差 |
| `noise.acceleration_variance` | 加速度过程噪声方差 |
| `noise.gyro_bias_variance` | 陀螺零偏过程噪声方差 |
| `noise.acceleration_bias_variance` | 加速度零偏过程噪声方差 |

这里的噪声字段是**方差而非标准差**，沿用各滤波内核的过程噪声约定。
Point-LIO 按逐点时间分组更新一次，不提供迭代次数和收敛阈值；写入这些字段会报错。
不同算法文件保留各自的默认噪声，切换算法时不会错误沿用上一种算法的噪声。

建议先确认时间同步、外参和初始位姿，再调整地图体素及匹配门限，最后调整噪声和求解器参数。
配置变更会在新建工厂时读取；已经创建的工厂及产品不会在运行中自动更新参数。

## 定位地图格式

```yaml
# config/slam.yaml
mode: localization
prior_map: maps/site.xyz
```

地图每行是地图坐标系下的 `x y z` 或 `x y z intensity`，坐标单位为 m：

```text
# 支持注释行和空行
1.0 0.0 0.2
1.2 0.0 0.2 25.0
```

地图至少需要五个有效点，并且不超过 `map.max_points`。实际定位应使用有足够三维几何结构的地图，
同时填写合理的 `frames.initial_pose`。定位模式下 CLI 只执行 `localize()`，不会融合扫描。

缺失字段、拼写错误、重复字段、非法数值、参数文件的算法标识不匹配都会报错。
未选中的算法参数文件不会被加载。
