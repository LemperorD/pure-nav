# 导航与自瞄调试界面

原始 Livox 点云、IMU 和 Hik 相机的驱动共享内存测试使用 `bin/test/test_driver_ui`，
不需要启动 SLAM；使用步骤见 [驱动共享内存可视化验证](../driver/README.md#驱动共享内存可视化验证)。

`src/app/ui.cpp` 是进程入口，`visual/` 存放 Pangolin 代码，`web/` 存放
局域网 HTTP 服务和浏览器客户端。默认仅运行 Web，不需要桌面环境。
可选开启 Pangolin：它在主线程运行，Python Web 服务由入口启动并回收，
两端共用 `run/navigation.json`。
关闭 Pangolin 窗口、结束 UI 进程会停止 Web 服务；Web 异常退出也会使 UI 进程
报错退出，以便总入口发现问题。

```bash
cmake -S . -B build -DPURE_NAV_UI_VISUAL=OFF
cmake --build build --target pure_nav_ui_process pure_nav_navigation_process -j4
bin/pure_nav_ui_process --check-config
bin/pure_nav_ui_process --config config/ui.yaml
```

普通构建默认关闭 Pangolin。如需本地窗口，用 `-DPURE_NAV_UI_VISUAL=ON`
构建，并将 `config/ui.yaml` 的 `visual.enabled` 改为 `true`；需先安装 Pangolin 到
`build/thirdparty/install`，或设置 `Pangolin_DIR`。各独立验证模式默认关闭图形
构建，可显式传入 `-DPURE_NAV_UI_VISUAL=ON`。快照图像编码依赖 libjpeg 开发库（Ubuntu：`libjpeg-dev`）。Web 依赖 Python 3 与 PyYAML（参数表单解析），
无 npm、外部字体或 CDN 资源。默认 `visual.enabled: false`、`web.enabled: true`，适合无桌面的机器人主机。

总入口 `config/pure_nav.yaml` 默认启用 UI 进程，运行 `bin/pure_nav` 即可一同
启动。首次访问时打开 `http://<导航主机的局域网IP>:8080`，地址和端口在
`config/ui.yaml` 配置。`0.0.0.0` 表示监听本机所有 IPv4 接口，不是客户端地址。
这个服务面向可信局域网，提供调试数据和自主模式目标接口，无登录。默认遥控建图不接受目标。

## 两套网络调试工作台

UI 进程统一启动两个 HTTP 监听端口，任一端口绑定失败会退出并释放另一个端口。
停止 UI 进程会同时释放两个端口；导航或自瞄进程停止不影响参数页面使用。

| 工作台 | 实时调试 | 参数调试 | 默认快照 |
| --- | --- | --- | --- |
| 导航 | `http://<主机IP>:8080/` | `http://<主机IP>:8080/parameters` | `run/navigation.json` |
| 自瞄 | `http://<主机IP>:8081/` | `http://<主机IP>:8081/parameters` | `run/autoaim.json` |

`config/ui.yaml` 中 `web.port` 和 `web.autoaim_port` 必须不同；
`autoaim_snapshot` 与 `config/autoaim.yaml` 的 `debug_snapshot` 应指向同一文件。
后者留空可关闭发布。旧自瞄配置缺少该字段时保持关闭，旧 UI 配置缺少新字段时
使用 8081 和相对 UI 配置的 `../run/autoaim.json`。

自瞄工作台显示检测框、类别/颜色/置信度、关键点、目标 ID、跟踪状态、
预测 XY 轨迹、图像会话与帧号、标定和同步状态、云台反馈/指令、角速度、
检测与处理耗时。并行模式包含装甲与符检测框；轨迹为当前模式的预测。
图像区域直接显示本帧输入图像，并叠加同帧检测框、类别、置信度与关键点。
支持 RGB8、BGR8、Mono8 和带行填充的相机缓冲；保持比例缩小至最长边 1280，
编码 JPEG（质量 80）后内嵌于同一 JSON 的 `image.data_url`，图像与检测不会跨帧配对。
网页先解码图像再整体更新，暂停时图像和叠加同时冻结。无效图像只显示框和不可用提示，
不沿用其他帧的图像。原始图像缓冲不会被调试编码修改。
刷新可选 20/10/5 Hz，支持暂停和快照下载；快照或图像超过 3 秒显示过期，
连接失败保留最后一帧。解算结果不代表设备已执行。

自瞄进程每帧解算完成后最多 20 Hz 原子发布，检测框最多 256 个、每框最多
32 个关键点，预测最多 201 点；64 位 ID/时间使用十进制字符串，非有限数值
使用 `null`。诊断发布失败只告警，不中断设备输出。未安装设备后端或未运行
自瞄时，工作台显示等待数据，参数页面仍可使用。

参数列表和读取/校验/保存接口按工作台隔离：导航端口只提供导航模块，自瞄
端口只提供自瞄模块；驱动选择、海康相机、进程入口、UI 配置为两边共用。
自瞄端口不接受导航目标接口。修改同一共用文件仍受 SHA-256 版本冲突检查保护。

单独启动某一套服务（不启动设备）：

```bash
python3 src/ui/web/server.py --workspace autoaim --snapshot run/autoaim.json --port 8081
python3 src/ui/web/server.py --snapshot run/navigation.json --port 8080
```

## 功能

- Pangolin：三维点云、车体完整姿态坐标轴、全局路径、局部轨迹，鼠标旋转、
  平移、缩放，图层切换、车辆跟随、暂停显示和相机复位。
- Web：默认三维轨道视图，WebGL 深度测试点云／真实立方体体素、按高度着色、
  完整四元数车体三轴；显示位姿/航向/速度/会话/规划状态、行驶轨迹，缩放、平移、
  图层开关、适应地图、跟随、暂停、两点测距及当前 JSON 快照下载。
- 两端独立控制显示，不影响导航线程。不同坐标系的地图/路径隐藏；无效、
  过期的规划不绘制。Web 行驶轨迹最多 5000 点，切换会话或参考系时清空。
- 传输失败和数据超过 3 秒未更新会明确提示；最后一帧保留供查看。
  离线回放的传感器单调时间可能与当前主机不一致，显示过期不代表回放失败。

导航调试台在桌面宽度下将侧栏放在左侧，地图在右侧。地图工具条上的
“收起侧栏”按钮可扩大视口。点云地图、当前配准扫描、三维占据、规划地形和距离切片均可
独立调节可见性。“多帧保留”提供 0.25–5 秒淡出窗口，每层最多八帧。
暂停冻结显示和淡出计时。定位会话或参考系改变时清空历史，先验二维底图作为静态图层显示。

## 高频局域网调试

浏览器默认以 20 Hz 请求快照，可切换为 10/5 Hz；每次请求完成后扣除耗时再等待，
不叠加并发请求或堆积旧帧。显示的 Hz 按不同 `published_ms` 的新帧实测，
不是浏览器绘制 FPS；导航发布目标为 20 Hz，仿真每两个 20 ms tick 发布一次
（25 Hz）。实际频率受地图大小、序列化、网络和设备性能影响。

WebGL 批量绘制点云和体素；相同地图消息头/分辨率/点数复用 GPU 缓冲，
地图内容变化时发布者必须更新消息头。相机交互通过 `requestAnimationFrame`
合并绘制，独立于网络请求。浏览器不支持 WebGL 时回退 Canvas。大于 1 KiB 的
响应在客户端支持时启用 gzip level 1，减小局域网传输量。仍使用有界 JSON
快照（地图最多 20000 点），并非原始雷达全量流或完整 ROS/RViz 插件系统。

无需联网加载 CDN 或前端依赖。启动后在其他设备访问
`http://<导航主机的局域网IP>:8080`。重用旧 CMake 构建目录时务必显式指定
`-DPURE_NAV_UI_VISUAL=OFF`，因为 CMake 会保留旧缓存值。

## 快照协议

`navigation.yaml` 的 `debug_snapshot` 指向输出文件，路径相对配置文件，留空
可关闭输出。UI 的 `snapshot` 必须指向同一文件。导航进程独立线程以 20 Hz
发布，退出前再发布最终帧；输出错误只记录告警，不使导航退出。

版本 1 JSON 包含 `published_ms`（Unix 毫秒）、`state_age_ms`（发布时定位年龄）、
`state`、`map`、`global_route` 和 `trajectory`。各消息保留 `frame`、`stamp_ns`、
`session`、`sequence`；64 位时间及标识使用十进制字符串，避免浏览器丢失精度。
枚举值沿用 `src/core/data/`，坐标单位 m，四元数顺序 `[x,y,z,w]`。
地图和规划点均为 `[x,y,z]`；非有限数值编码为 JSON `null`，Web 跳过无效点，
Pangolin 拒绝该帧。地图最多 20000 点，每条规划最多 2000 点，按原顺序均匀
抽样。调试抽样不修改算法原始数据。

发布时使用同目录唯一临时文件再原子替换，客户端不会读取到半帧。
每个输出文件只允许一个导航发布者。Web 读取固定路径，提供
`GET /api/snapshot`、`/`、`/app.js`、`/scene.js`、`/style.css`，快照未就绪或无效时返回 503，
不暴露文件浏览或路径选择。目标写入接口见下文；快照读取上限为 8 MiB。

```bash
cmake -S . -B build/ui -DPURE_NAV_APP_ONLY=ON -DPURE_NAV_UI_VISUAL=ON \
  -DPURE_NAV_BIN_DIR="$PWD/build/ui/bin"
cmake --build build/ui -j4
ctest --test-dir build/ui --output-on-failure
```

测试覆盖 JSON 编码/原子替换、有界快照、HTTP 资源边界、无效帧恢复和数据过期。
图形窗口需要桌面和 OpenGL 环境，编译测试不能替代实际窗口渲染验证。

可用 EGL/OpenGL 离屏驱动时，可额外执行真实双端生命周期检查：

```bash
python3 src/ui/test/test_process.py build/ui/bin/pure_nav_ui_process
```

该检查启用 Pangolin 的 `headless://` 窗口与软件 EGL，验证两端同时存活、
端口占用导致统一退出，以及 SIGTERM 后 Web 子进程和端口被释放。

## 俯视选点与三维地图

点击“选点 / 拖动设航向”会自动切换到俯视并显示十字光标，在地图上按下选择位置，
拖动设置航向，松开后点击“发送目标”；也可在数值框输入 XYZ 和角度。
尚未选择当前会话的目标时点击“发送目标”，会直接进入选点模式，不会发送默认坐标。取消任务会提交 Hold，导航
接收后清空路径并停车。页面显示排队、已接收和规划状态；HTTP 202 只表示进入
信箱。导航任务的几何可达性由规划器和地形防护判断，不根据地图像素放行。

实际自主运行需要 `navigation.yaml` 的 `motion: autonomous`、`web_goals: true`、
有效先验地图和完整设备后端。默认遥控建图保持只读。无硬件可运行
`bash scripts/runSimulation.sh` 验证完整 Web 选点链路（详见仿真说明）。

“地图图层”可以分别勾选点云、三维占据体素、规划地形、ROG-Map ESDF 切片和先验二维栅格，
有数据的图层可同时叠加。图层设置在同一浏览器标签页中保留。
三维视角下左键拖动改变方位和俯仰，右键或 Shift 拖动平移，滚轮缩放，也可用滑块改变俯仰和点大小。
点云来自 SLAM；体素来自 ROG-Map，使用真实三维中心坐标和分辨率，最多抽样
20000 个已占据格。未知格和空闲格不绘制；没有占据输入时显示空图层。
选点限于俯视视角，地图切换不更改导航使用的地图或参考系。

快照协议仍为版本 1，新增可选 `occupancy`、`accepts_goals` 和 `goal`。
`occupancy` 包含消息头、`resolution_m` 及体素中心 `points`；`goal` 包含
`task_id` 字符串、任务类别、目标坐标及信箱处理状态。旧客户端忽略新增字段。

`POST /api/goal` 接收 JSON `action`（go/cancel）、`x/y/z/yaw`（m/rad）、
`frame`（1=Map,2=Odom）、`session`（十进制字符串）；必须带
`Content-Type: application/json` 和 `X-Pure-Nav: 1`，Origin 必须同源。
服务校验模式、定位与会话后，原子写入固定的 `<snapshot>.goal.json`，不接受任意
路径。单文件信箱采用后写覆盖，导航约 10 Hz 消费；同一时刻只支持一个操作者。
新请求须在 30 秒内被消费，任务最多有效 300 秒；导航重启后不会执行旧请求。
已接管的 Web 任务过期、损坏或会话变化后保持 Hold，直到收到新有效请求。
信箱接口面向可信局域网，当前没有账号鉴权；跨来源请求保护不等于用户认证。

## 网页参数调试

在导航调试台页顶点击“参数修改”，或访问
`http://<导航主机IP>:8080/parameters`。左侧选择参数模块，右侧按组显示中文
标签与单位：数值参数使用数字框，开关使用切换控件，算法和枚举使用下拉框，
外参/四元数使用多个坐标框，驱动选择使用多选开关，文件列表可添加和移除条目。
页面不再显示 YAML 编辑器。“检查参数”仅检查；“保存参数”（Ctrl/Cmd+S）
会校验输入值并自动写回原文件中对应参数。无需导航快照也可使用本页。

首次使用需安装 PyYAML（Ubuntu 的 `python3-yaml` 或项目 requirements）：

```bash
python3 -m pip install -r src/ui/web/requirements.txt
```

默认完整构建 `bash scripts/autoBuild.sh project` 会产出
`bin/pure_nav_config_check`；服务使用 PyYAML 的语法树和源码位置映射表单字段。校验程序调用
实际驱动、SLAM、规划、控制、ROG-Map、导航、仿真与进程配置加载器，拒绝
重复键、未知字段、无效范围和模块加载器检查的组合约束；不初始化设备或算法。
UI 参数使用 `pure_nav_ui_process --check-config` 检查，包括当前构建的图形能力。
这属于静态配置校验，不能替代硬件连通性、标定精度和实际运动验证。

可编辑已实现模块的 YAML，包括 `config/` 内的进程/驱动/Point-LIO/
ROG-Map/仿真配置，以及 `src/navigation/nav_common/` 中的其他 SLAM、规划和
控制模块内部 `config.yaml`。页面不会迁移这些文件或新建第二套参数。
自瞄进程、颜色检测、TensorRT/CUDA、ONNX Runtime、OpenVINO 检测及跟踪、
云台解算配置在 8081 自瞄参数服务的白名单内。上游原始配置及 Livox SDK 网络 JSON 不在白名单内。

表单只提交改动字段，服务根据读取版本的语法树定位值，拒绝未知字段、类型错误、
不支持的枚举和只读标识修改。定点替换保留其余字段、注释与排版；列表长度变化
时该列表会转为行内写法。YAML 别名和复杂自定义类型不支持表单编辑。
保存使用同目录临时文件校验后原子替换，每次有内容变化的保存均先将原文件
备份至 `run/parameter_backups/<模块>-<时间戳>.yaml`。文件保留原权限，
校验失败或备份失败不覆盖原文件。页面持有 SHA-256 版本号，其他页面或程序
修改文件后，旧版本提交返回 409；重新读取、合并后再保存。服务内的校验/保存
串行执行；外部文件编辑器不受服务锁保护，应避免在网页保存的同时直接改文件。
备份不会自动清理，需要恢复时可停用相关进程后将备份复制回原路径。

**保存不热更新内存参数，也不自动重启进程。** 请在合适时机重启相关进程；
UI 监听地址/端口变更也在重启后生效。可单独启动参数服务，不启动硬件：

```bash
python3 src/ui/web/server.py --snapshot run/navigation.json --host 127.0.0.1 --port 8080
```

接口：`GET /api/parameters` 返回固定文件列表，
`GET /api/parameters?id=hik` 返回表单字段、内容及版本，
`POST /api/parameters/validate` 与 `POST /api/parameters/save` 接受
`{"id":"hik","values":{"[\"frame_rate\"]":25.5},"revision":"读取到的 SHA-256"}`。
字段 ID 由读取接口提供；嵌套参数的 ID 是路径数组的 JSON 字符串。
旧版 `content` 整文提交接口仍保留供现有工具使用，网页只提交 `values`。
写接口要求同源、`Content-Type: application/json` 与 `X-Pure-Nav: 1`，
文件内容最多 256 KiB，不接受任意路径或符号/硬链接。
该服务沿用现有可信局域网无登录模式，能访问服务的操作者可修改白名单配置。

验证命令：

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
```

`ui_parameters` 在隔离临时目录中使用真实校验程序，覆盖 17 个配置文件、
表单类型/枚举/只读字段校验、定点写回/坐标/布尔/列表、注释及字符串语义保留、
有效保存和备份、非法范围/重复键/未知键/算法归属/组合约束、旧版本冲突及 HTTP 边界。

## 20261203 导航图层

地图选择器支持点云、三维概率占据、实际规划地形及 ROG-Map 原生 ESDF 水平切片。
地形按语义着色；ESDF 按真实距离（m）红近蓝远，未知和未更新区域不填色。
距离切片在当前跟踪参考点高度上方 0.2 m（仿真为底盘参考点），由占据建图线程采样，最多 20000 点。
它是三维 ESDF 的一个截面，不能作为完整车体碰撞距离。

先验二维栅格独立开关，支持 map-server 的 P5 PGM/YAML，保留分辨率、原点、yaw
和图像上下方向。`runSimulation.sh --world` 自动选择对应先验；普通 UI 在
`config/ui.yaml` 的 `web.prior_map` 填写二维地图 YAML（相对 UI 配置文件）。
自定义 HTTP 启动也可传入 `--prior-map /path/to/map.yaml`。未配置时明确显示不可用。
先验栅格仅供参考；当前 JPS 全局规划实际读取 `TerrainMap.surface`，不直接读取 PGM。
仿真地图 YAML 的 `origin` 已换算到 `Map=World`，因此底图、地形和 `odom` 车辆
位姿在同一画布；替换地图时需同步更新 `origin`。

坐标系开关包括 map、odom、base_footprint、chassis、gimbal、gimbal_yaw、gimbal_pitch、lidar、imu、camera。
仿真从实际 ECM link 世界位姿发布传感器和机构坐标；导航落地后以已知出生位姿
初始化 Odom（车辆位姿保留出生点平移和姿态），固定 World/Map/Odom 重合，
未接入重定位。Map/Odom 根坐标由导航层发布，不由物理桥伪造；
缺少变换的坐标系禁用开关，避免把没有标定的传感器画在底盘原点。
快照增加 `surface`、`esdf`、`frames` 与路径 `recovering` 字段，保持版本 1 的已有字段兼容。
验证结果及截图见 [20261203 实施报告](../../assets/docs/research/IMPLEMENTATION_20261203.md)。
