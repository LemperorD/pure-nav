## 7. 可视化、快照协议与渲染接口

导航线程不直接操作窗口。发布者写固定版本 JSON，Pangolin 和 Web 独立读取同一文件。
配置入口是 `config/ui.yaml`，路径相对 YAML；默认只有 Web 启用。可视化不改变地图、
算法时钟、线程状态或导航授权。

### 7.1 C++ 发布接口

头文件 `ui/debug_snapshot.hpp`，链接 `pure_nav_ui_snapshot`。

```cpp
pure::ui::writeDebugSnapshot(path, state, map, global_route, trajectory, extras);
```

`extras` 为 `SnapshotExtras{occupancy,goal,accepts_goals,goal_status}`，默认可省略。
occupancy 是 `shared_ptr<const GridMap3D>`，函数只读取快照。父目录自动创建，同目录
唯一临时文件写好后原子替换；失败抛异常并保留旧文件。每个输出路径只允许一个发布者。

调用方负责限频以及传入点云/轨迹的大小。`NavigationRuntime::debugSnapshot()`
提供已限制至地图 20000 点、路径各 2000 点的副本；不要误以为直接调用写函数一定会
对所有传入点云/轨迹限长。写函数内部将占据体素抽样到最多 20000 个已占据格。
导航入口约 20 Hz 写快照，退出前再写最终帧；文件写入错误记录告警。

### 7.2 版本 1 JSON 字段

| 字段 | 类型 / 单位 / 意义 |
|---|---|
| `version` | 整数 1 |
| `published_ms` | Unix 毫秒数，用于浏览器数据年龄 |
| `state_age_ms` | 发布时定位单调时间距发布者当前单调时钟的年龄，非负 ms |
| `state` | header + `status,valid_until_ns,position,orientation,velocity` |
| `map` | header + `points`，每点 `[x,y,z]` m |
| `global_route,trajectory` | header + `status,valid_until_ns,task_id,points` |
| `occupancy` | header + `resolution_m,points`；points 是已占据体素中心，非完整栅格 |
| `accepts_goals` | 是否配置为自主模式且启用 Web 信箱 |
| `goal` | `task_id,task,status,target`；status 为信箱处理标识，target 为 XYZ |
| `age_ms,stale` | HTTP 服务读取时派生字段，原始发布文件不必包含 |

header 展开为 `stamp_ns,session,sequence,frame`。所有 ns/64 位身份字段及 task_id
以十进制**字符串**编码；不要在 JavaScript 中先 Number 再转字符串。
`frame`、status、task 是整数枚举。state.status 是 `LocalizationState`，
route.status 是 `PlanStatus`，不能当作 `DataStatus` 解释。
四元数 `[x,y,z,w]`，非有限数值写为 null，不输出 JSON NaN/Infinity。

```json
{
  "version": 1,
  "published_ms": 1795939200000,
  "state_age_ms": 10,
  "state": {
    "stamp_ns": "123456789000", "session": "42", "sequence": "100", "frame": 1,
    "status": 1, "valid_until_ns": "123556789000",
    "position": [0,0,0], "orientation": [0,0,0,1], "velocity": [0,0,0]
  },
  "map": {"stamp_ns":"123456789000","session":"42","sequence":"1","frame":1,"points":[]},
  "global_route": {"stamp_ns":"0","session":"42","sequence":"0","frame":1,"status":0,"valid_until_ns":"0","task_id":"0","points":[]},
  "trajectory": {"stamp_ns":"0","session":"42","sequence":"0","frame":1,"status":0,"valid_until_ns":"0","task_id":"0","points":[]},
  "accepts_goals": false
}
```

以上是字段格式示例，时间与 session 是占位值，不可直接用于运行请求。
HTTP 读取上限 8 MiB；快照版本/结构错误返回 503。过期但结构正确的快照仍返回 200，
`stale = age_ms + state_age_ms > 3000`。显示保留旧帧并标注过期，不能据此继续控制。

### 7.3 Pangolin 本地接口

头文件 `ui/visual/viewer.hpp`，可选目标 `pure_nav_ui_visual`：

| API | 合同 |
|---|---|
| `runViewer(snapshot,stop_requested={})` | 在**主线程**创建和运行窗口；每 200 ms 读版本 1 文件；正常关闭返回 0，窗口等失败抛异常 |
| `viewerInterrupted() noexcept` | 查询退出原因相关状态，供 UI 入口区分用户中断和外部服务退出 |

支持点云、完整车体姿态轴、全局/局部路径、跟随、图层、暂停及视角复位。
输入有非有限数值等无效内容时拒绝该帧。通过 `PURE_NAV_UI_VISUAL=ON` 构建并将
`visual.enabled` 置 true；构建缺少视觉能力却启用时配置校验会拒绝。
`pure_nav_ui_process` 负责 Web 子进程的启动回收，Web 意外退出会反馈给 UI 主进程。

### 7.4 浏览器渲染扩展

`src/ui/web/scene.js` 的全局 `MapScene` 是前端内部扩展类，不是 npm 包：

| 调用 | 输入 / 返回 |
|---|---|
| `new MapScene(canvas)` | 创建 WebGL 上下文、shader 和缓冲；不可用抛 Error，应用可回退 Canvas |
| `draw(layer,camera)` | layer 包含 points、header 和可选 resolution_m；上下文丢失 false，否则绘制/隐藏后 true |

camera 字段：`width,height,dpr,center[3],zoom,azimuth,elevation,top,visible,voxel,pointSize`。
尺寸为 CSS 像素，dpr 为设备像素比，角度 rad，center 为世界 XYZ。voxel 且分辨率
有效时绘制真实立方体，否则绘制点。非有限点跳过。
GPU 缓冲复用键包含 session/frame/sequence/stamp_ns/resolution_m/点数；发布者更改
内容时必须更新身份，不能保持同一消息头只更换坐标。

`app.js` 负责轮询和交互：默认 20 Hz，可选 10/5 Hz；前一请求完成后再调度下一次，
不叠加请求。行驶轨迹最多 5000 点，参考系/会话变化清空；选点限俯视，显示状态和
导航目标接口分开。前端没有通用机器人命令 SDK，集成优先使用下一章 HTTP。

驱动原始点云/图像诊断另见 `bin/test/test_driver_ui` 与
[驱动可视化说明](../../../src/driver/README.md)，不依赖导航快照或 SLAM。

### 7.5 驱动诊断消费者扩展

目标 `pure_nav_driver_monitor` 对外提供 `driver_monitor.hpp` 和
`camera_monitor.hpp`，命名空间 `pure::driver::test_ui`。源码虽位于 test_driver/ui，
但该目标与手工诊断程序随默认驱动构建生成；它是诊断扩展接口，不是运动控制接口。

| API | 返回和并发 |
|---|---|
| `DriverMonitor(const LivoxConfig&)` | 保存 IPC 配置，不初始化 SDK、不等待硬件 |
| `DriverMonitor::poll()` | 有界消费最多 512 消息；未连接时约每 500 ms 重试 |
| `DriverMonitor::snapshot()` | 线程安全有界副本：连接/错误、包帧数、missed/invalid/time_rewinds、最新点云/IMU及最近最多 1000 个 IMU |
| `CameraMonitor(HikConfig)` | 保存图像共享内存名称与大小，不打开 MVS |
| `CameraMonitor::poll()` | 读取最新帧；未连接约每 500 ms 重试 |
| `CameraMonitor::snapshot()` | `CameraSnapshot`：attached、frames、missed、invalid、fps、received、error 和只读共享 image |

poll 与 snapshot 可并发，消费者不创建/删除生产者环。attached 仅表示映射成功，
不表示生产者仍在发布；missed 是共享内存发布缺口，不直接代表 UDP 或相机网络丢帧。
驱动重启后应重新创建消费者以连接新会话。
