# 导航调试界面

原始 Livox 点云、IMU 和 Hik 相机的驱动共享内存测试使用 `bin/test/test_driver_ui`，
不需要启动 SLAM；使用步骤见 [驱动共享内存可视化验证](../driver/README.md#驱动共享内存可视化验证)。

`src/app/ui.cpp` 是进程入口，`visual/` 存放 Pangolin 代码，`web/` 存放
局域网 HTTP 服务和浏览器客户端。默认同时运行两端：Pangolin 在主线程运行，
Python Web 服务由入口启动并回收，两端共用 `run/navigation.json`。
关闭 Pangolin 窗口、结束 UI 进程会停止 Web 服务；Web 异常退出也会使 UI 进程
报错退出，以便总入口发现问题。

```bash
cmake -S . -B build -DPURE_NAV_UI_VISUAL=ON
cmake --build build --target pure_nav_ui_process pure_nav_navigation_process -j4
bin/pure_nav_ui_process --check-config
bin/pure_nav_ui_process --config config/ui.yaml
```

普通构建默认开启 Pangolin，需先按仓库现有流程安装到
`build/thirdparty/install`，或设置 `Pangolin_DIR`。各独立验证模式默认关闭图形
构建，可显式传入 `-DPURE_NAV_UI_VISUAL=ON`。Web 只依赖 Python 3 标准库，
无 npm、外部字体或 CDN 资源。没有桌面时可以单独关闭 `ui.yaml` 中的
`visual.enabled`；正常运行配置默认两端都为 `true`。

总入口 `config/pure_nav.yaml` 默认启用 UI 进程，运行 `bin/pure_nav` 即可一同
启动。首次访问时打开 `http://<导航主机的局域网IP>:8080`，地址和端口在
`config/ui.yaml` 配置。`0.0.0.0` 表示监听本机所有 IPv4 接口，不是客户端地址。
这个服务面向可信局域网，提供只读调试数据，无登录或运动控制接口。

## 功能

- Pangolin：三维点云、车体完整姿态坐标轴、全局路径、局部轨迹，鼠标旋转、
  平移、缩放，图层切换、车辆跟随、暂停显示和相机复位。
- Web：俯视地图、位姿/航向/速度/会话/规划状态、行驶轨迹，缩放、平移、
  图层开关、适应地图、跟随、暂停、两点测距及当前 JSON 快照下载。
- 两端独立控制显示，不影响导航线程。不同坐标系的地图/路径隐藏；无效、
  过期的规划不绘制。Web 行驶轨迹最多 5000 点，切换会话或参考系时清空。
- 传输失败和数据超过 3 秒未更新会明确提示；最后一帧保留供查看。
  离线回放的传感器单调时间可能与当前主机不一致，显示过期不代表回放失败。

## 快照协议

`navigation.yaml` 的 `debug_snapshot` 指向输出文件，路径相对配置文件，留空
可关闭输出。UI 的 `snapshot` 必须指向同一文件。导航进程独立线程以 5 Hz
发布，退出前再发布最终帧；输出错误只记录告警，不使导航退出。

版本 1 JSON 包含 `published_ms`（Unix 毫秒）、`state_age_ms`（发布时定位年龄）、
`state`、`map`、`global_route` 和 `trajectory`。各消息保留 `frame`、`stamp_ns`、
`session`、`sequence`；64 位时间及标识使用十进制字符串，避免浏览器丢失精度。
枚举值沿用 `src/core/data/`，坐标单位 m，四元数顺序 `[x,y,z,w]`。
地图和规划点均为 `[x,y,z]`；非有限数值编码为 JSON `null`，Web 跳过无效点，
Pangolin 拒绝该帧。地图最多 20000 点，每条规划最多 2000 点，按原顺序均匀
抽样。调试抽样不修改算法原始数据。

发布时使用同目录唯一临时文件再原子替换，客户端不会读取到半帧。
每个输出文件只允许一个导航发布者。Web 仅读取固定路径，提供
`GET /api/snapshot`、`/`、`/app.js`、`/style.css`，快照未就绪或无效时返回 503，
不暴露文件浏览、路径选择或写入接口。快照读取上限为 8 MiB。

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
