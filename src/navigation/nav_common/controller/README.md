# 控制产品

公共入口为 `nav_common/controller.hpp` 中的
`pure::controller::makeFactoryFor("omni_pid")`，自动读取 `backends/omni_pid/config.yaml`。
与 SLAM 相同，工厂保存已校验的配置快照，每次创建独立、未初始化的产品。
链接 `pure_nav_controller`，通过 `createTypedProduct()` 获取产品，调用 `init()`，
然后经 `core::IControl::control()` 输入快照。`getCtrlAlg()` 返回 `kPid`。

`algorithm: omni_pid` 使用原有 PID 核心进行全向平移和航向跟踪。
PID 使用每次输入的 `dt_s`（0 < dt_s <= 1），保留积分及微分历史；`init()`、
任务切换或拒绝输入时重置 PID。控制器应由独立控制线程按 `getFreq()` 调度，
不要依赖规划更新唤醒。

检查定位、轨迹、地形期限、坐标系、地形版本及路径足迹，并复核短时预测运动。
共用规划器的保守二维地形约束。车体系输出受机器人速度及角速度上限约束，
有效期限不超过定位、轨迹、地形和配置的命令期限。无效输入、重复/倒退时间或
预测碰撞返回无效零速；Arrived 返回有效零速。尚未 `init()` 时抛异常。

默认配置列出频率、命令期限、地形年龄、前视距离、终点位置容差及平移/旋转
PID 参数。未知键、重复键、非法算法或数值在创建工厂时即报错。

独立构建和联合工厂合同测试参见 `../planner/README.md`。

进程不配置调参文件路径；`makeFactory(path)` 保留供模块单独调试和测试。
