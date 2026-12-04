# 20261203 计划实施与验证

本次完成导航网页图层、自瞄真实相机与双车场景、障碍重叠脱困，以及 RMUC 2025/2026 场地检查。

## 使用

```bash
bash scripts/autoBuild.sh project -D PURE_NAV_WITH_GAZEBO_SIM=ON
bash scripts/runSimulation.sh --world rmuc_2026 --gui
```

导航工作台为 `http://127.0.0.1:8080`，自瞄工作台为 `http://127.0.0.1:8081`。
没有 GUI 时可用 `--render-sensors` 启用 Ogre2/EGL。需要纯 CPU 调试时省略渲染选项，
自瞄页面会明确显示理想虚拟相机来源。`--world rmuc_2025` 可切换另一张 RMUC 场地。

## 导航显示

- 独立显示对应场地的二维 PGM 先验，保留 YAML 分辨率、原点、yaw 和图像方向。
- 地图下拉框支持点云、三维占据、地形语义、ROG-Map 原生有符号 ESDF 水平切片。
- ESDF 距离单位为 m，红近蓝远，未知区域留空；仿真切片位于底盘参考高度上方 0.2 m，实机按当前跟踪参考点高度取切片。
- 每个坐标系独立开关。仿真发布 map、odom、base_footprint、chassis、gimbal、gimbal_yaw、gimbal_pitch、lidar、imu、camera；没有实际变换时禁用相应开关。
- 普通 UI 进程可在 `config/ui.yaml` 的 `web.prior_map` 指定二维地图 YAML；仿真统一入口按 `--world` 自动选择。

当前 JPS 全局规划读取 `TerrainMap.surface`，二维先验是调试参考层。ROG-Map 输出概率占据及距离场，
不以未知区域代替空闲地面。地形共享快照在新地形到来时生成，网页发布不重复复制整张地形图。

![RMUC 2026 地形与先验栅格](../simulation_render/20261203/navigation.png)

![ROG-Map ESDF 切片](../simulation_render/20261203/esdf.png)

## 自瞄与双车

原页面看不到仿真画面有两个原因：快照没有传输图像，而且原闭环仅生成理想针孔相机里的蓝色矩形。
现在 JPEG 与检测结果同帧发布，网页完成图像解码后整体更新，暂停时同步冻结。

启用渲染后，自瞄订阅实际 Gazebo 工业相机 RGB 帧。相机分辨率为 1920×1080，JPEG 按比例缩至最长边 1280。
超过 0.3 s 的相机帧不可用，明确显示图像缺失；不使用虚拟矩形填补真实相机断流。
相机外参和云台俯仰轴参考点取物理 link 位姿，避免用底盘原点解算近距离目标导致抬头丢失。

统一入口增加 `autoaim_target_robot`，保留整车动力学、碰撞及外观，删除目标车传感器。
正面附加 135×55 mm 蓝色发光标定板供 color_detector 检测，支持实景背景、遮挡与关节跟随调试。
目标车距离默认 1.2 m，可用 `--target-distance 3` 修改；RMUC 2026 出生点前方建筑会遮挡更远目标。
`--no-autoaim` 关闭自瞄及自动生成目标车。自定义世界配置不被自动改写。

RMUC 2026 的 5 s 实际渲染测试观察到 **84 个不同传感器帧号**的有效图像/检测/解算快照，
总计 **250 次有效解算**。最终检测框中心相对相机主点角误差约 0.0595 rad。
该角误差包含相机与俯仰轴的安装偏移，不等于弹道命中误差，也不是整车四板预测评测。

![Gazebo 实际目标车与同帧检测框](../simulation_render/20261203/autoaim.png)

截图来自已保存的验证帧，截图时仿真已结束，因此页面保留过期提示；没有修改时间戳冒充实时画面。
原始统计见 [渲染测试结果](../simulation_render/20261203/rendered_autoaim.json)。

## 障碍重叠脱困

当车体膨胀包络已与已知障碍重叠时，规划器依据重叠势场梯度估计外法线，生成不超过 1 m 的退出直线。
允许的障碍格仅限起点已经重叠的集合，沿退出线采样的重叠深度不能增加，终点须通过完整足迹检查。
未知、坑洞、无支撑、过期观测和不合格坡面不能触发脱困。

局部轨迹标记 `recovering`，控制器每周期用最新地形重算退出方向，速度不超过 0.12 m/s，禁止转向。
整个命令有效时间内的位移不得超出已验证退出线。一次脱困最多 8 s、距离起点最多 1 m，
持续卡住则停车；解除重叠后回到普通规划。PID 与 MPC 均测试了实际积分退出和拒绝朝障碍深入的伪造路径。

## RMUC 地形检查与边界

原真值适配将接近车辆当前高度的表面归为平地，其余表面归为障碍，无法完整显示连续坡面和顶棚下空间。
现在从碰撞三角面取单位法向，并沿连续支撑面连接坡道与平台；顶棚下同时采样地面和净空，
标记通道候选并保持 Restricted，未直接授权洞口穿行。

对两个实际场地加载、车辆落地、扫描融合后，得到下列 0.2 m 地形采样统计：

| 场地 | 平地格 | 坡面格 | 通道候选格 | 障碍格 | ESDF 有效切片点 |
| --- | ---: | ---: | ---: | ---: | ---: |
| RMUC 2025 | 9528 | 588 | 472 | 1012 | 636 |
| RMUC 2026 | 9696 | 697 | 325 | 962 | 839 |

统计来自 CPU 几何真值与 CPU 瞬时扫描；渲染场景取样会随车辆落地数值误差出现边界格变化。
格数是面积采样数，不是独立坡道或洞口数量，也不代表实车感知精确率。
通道候选只检查垂直支撑和净空，尚未证明横向开口连通性、完整三维扫掠体或多层路径可达性。
缺少回波保持未知，不据此认定坑洞。真实雷达地形分类及硬件脱困仍需实车验证。
原始统计见 [地形检查结果](../simulation_render/20261203/terrain_counts.json)。

## 验证命令

```bash
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
python3 src/simulation/test/test_rendered_autoaim.py bin/pure_nav_sim_navigation --world rmuc_2026
python3 scripts/generateApiManual.py --check
python3 scripts/buildDocs.py --check
```

完整构建与测试构建均通过；默认回归 62/62 通过。真实渲染额外执行了 RMUC 2026 测试，
也可开启 `PURE_NAV_TEST_RENDERING=ON` 后通过 CTest 运行渲染传感器与自瞄测试。
新增测试覆盖 JPEG/同帧快照、PGM 首像素为空白字节、栅格坐标与 ESDF 距离、地图会话重置、
坡面法向/通道净空、PID/MPC 脱困闭环、方向拒绝、未知/坑洞拒绝和脱困超时。
HTTP/Gazebo 测试需要本机端口与共享内存；本次在允许这些资源的环境中实际运行。
