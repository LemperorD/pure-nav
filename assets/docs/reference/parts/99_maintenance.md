## 12. 验证范围与文档维护

### 12.1 文档来源和再生成

手册说明源在 `assets/docs/reference/api/*.md`，导航说明来自原 `NAVIGATION_API.md` 的正文，
自瞄说明来自重写后的 `AUTO_AIM_API.md`。精确 C++ 附录读取当前头文件，Python 签名
通过 AST 读取，参数白名单从 `parameters.py` 的 CONFIGS 读取；不导入或启动业务服务。

```bash
python3 scripts/generateApiManual.py
python3 scripts/generateApiManual.py --check
```

需要仓库已有的 `python3-markdown`（Python 模块 markdown）。第一条同时更新导航、
自瞄和统一手册的 Markdown/HTML；第二条只检查生成物一致性和本地链接，不写文件。
HTML 无 CDN、远程字体或在线脚本依赖，可直接打开；Ctrl+K 搜索、Enter/Shift+Enter
切换匹配，浏览器打印可保存 PDF。API 文档不会自动代表二进制 ABI 版本保证。

接口改动时应更新说明源及生成器清单，再重新生成。新增公开头文件要加入清单并
注明稳定入口还是模块扩展；不要只改生成后的附录。只改文档不要求重新运行全部
C++ 构建；业务接口代码改动仍遵守仓库 `AGENTS.md` 的构建验收。

### 12.2 模块测试与真实设备边界

| 模块 | 主要测试 / 验证入口 |
|---|---|
| core / 工厂 | core_contracts、motion_factories、autoaim_contracts |
| 驱动 / IPC | driver_configuration、driver_contracts、hik_shared_memory、driver_monitor、test_livox_driver |
| 定位 / 导航 | SLAM 工厂测试、rog_map/rog_map_runtime、app_runtime/app_backend、nav_jps/nav_pid/mpc_tracking |
| 自瞄网络 | autoaim_armor_detector、app_autoaim_config_validation、test_armor_inference |
| 快照 / Web | ui_snapshot、ui_web、ui_web_client、ui_parameters、goal_command |
| 仿真 | simulation_contracts、gazebosim_contracts、simulation_lidar_projection、simulation_mesh_rays、仿真闭环到达测试 |
| 公共工具 / 标定 | 环形缓冲、滤波、几何变换、日志和 IMU 标定各模块测试 |

实际已注册测试名可用 `ctest --test-dir build -N` 查询；可选构建会改变列表。
HTTP 测试需允许 localhost socket；Gazebo Transport/渲染和 Pangolin 需对应运行环境。
模型推理测试需 SDK 与权重；驱动模拟测试不能证明真实设备能取流。
仿真导航使用真值输入，不能替代实车时间同步、LIO 精度、地形估计、云台零位或
设备协议验证。手册中的示例仅表达接口调用，不能当作独立运动授权。

### 12.3 接入前的错误定位

| 现象 | 先检查 |
|---|---|
| 配置校验成功但 init 失败 | 模型/世界/设备存在性、SDK 编译开关、驱动、权限、同名共享内存 |
| 无检测 | 成功空检测与 kInvalid 分开；模型契约、input_scale、target_color，读取 lastError |
| tracker Lost / 解算无效 | 图像时刻和观察者对齐、标定、严格递增时间、期限和参考系 |
| 导航返回零速 | 定位 Tracking、新鲜地形、机器人能力、任务、轨迹期限和地图身份 |
| HTTP 200 但画面过期 | stale/age_ms/state_age_ms、发布者是否更新、实际时钟域 |
| 目标 queued 但没有运动 | 快照 goal 回执、任务期限、地形/规划状态；202 不表示可达 |
| 参数保存后没有变化 | 已创建工厂持有快照；保存不热更新、不自动重启 |
| 共享内存无新消息 | 会话是否重启需要重连、容量/布局一致、missed 是否增加 |

## 13. 精确 C++ 声明附录

按模块收录当前工作区头文件原文并去重。附录可能含模板 inline 实现和私有成员，
用于核对真实签名、字段默认值及所有权约束；不因此将内部成员升级为稳定公共 API。
源码链接指向仓库文件，声明名称可以在离线 HTML 中全文搜索。

<!-- API_HEADERS_BEGIN -->
