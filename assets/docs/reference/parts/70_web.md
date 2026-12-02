## 8. Web HTTP 与 Python API

实现入口 [server.py](../../../src/ui/web/server.py)。服务为标准库
`ThreadingHTTPServer`，只暴露固定资源、导航快照、目标信箱和白名单参数。
默认 `0.0.0.0:8080`，当前为可信局域网无账号认证模式。同源检查是请求来源保护，
不是用户鉴权。没有 WebSocket、SSE、直接底盘速度或自瞄控制 HTTP 接口。

### 8.1 路由总表

| 方法 / 路径 | 成功返回 | 主要失败 |
|---|---|---|
| `GET /` | 200 导航工作台 HTML | 固定资源不可读取时由服务处理异常 |
| `GET /parameters` | 200 参数表单 HTML | 同上 |
| `GET /app.js,/scene.js,/style.css` | 200 固定 JS/CSS | 其他未列入路由 404 |
| `GET /parameters.js,/parameters.css` | 200 参数页资源 | 未知路径 404 |
| `GET /api/snapshot` | 200 版本 1 快照，加 age_ms/stale | 缺失、过大、坏格式/版本 503 |
| `POST /api/goal` | 202 `{"task_id":"...","status":"queued"}` | 400/403/409/503，见下文 |
| `GET /api/parameters` | 200 `{"files":[{"id","name","path"},...]}` | 服务未启用 503 |
| `GET /api/parameters?id=<id>` | 200 `id,content,revision,fields` | 未知 ID/非法文件/编码 400，服务未启用 503 |
| `POST /api/parameters/validate` | 200 `valid:true,saved:false,diff,revision,fields` | 400/403/409/503 |
| `POST /api/parameters/save` | 200；有改动时 saved:true、新 revision 和 backup | 400/403/409/503 |

统一响应设置 no-store、nosniff、同源 CSP。支持 `Accept-Encoding: gzip` 时，超过
1024 字节的响应使用 gzip level 1，并给出 Content-Encoding/Vary。错误体有 JSON
也有 text/plain，客户端应先检查 Content-Type，不能对所有错误无条件解析 JSON。

### 8.2 写请求通用约束

两个参数 POST 和目标 POST 均要求：`Content-Type: application/json`、
`X-Pure-Nav: 1`；不接受 Transfer-Encoding。必须提供正 Content-Length。
Origin 若存在，必须精确等于 `http://` + Host；省略 Origin 的命令行客户端仍需
自定义请求头。当前没有 TLS/代理头感知接口约定。

### 8.3 导航目标请求与信箱

请求必须恰好含 7 个字段，cancel 也必须包含全部字段：

```json
{"action":"go","x":4.0,"y":0.0,"z":0.0,"yaw":0.0,"frame":1,"session":"42"}
```

| 字段 | 约束 |
|---|---|
| action | go 或 cancel |
| x,y,z | 有限数字，绝对值 ≤100000，单位 m；bool 不作为数值 |
| yaw | 有限数字，绝对值 ≤100，rad |
| frame | 整数 1=Map 或 2=Odom，与当前快照相同 |
| session | 与当前 state.session 完全一致，使用读取到的十进制字符串 |

正文 ≤4096 字节。服务要求新鲜快照、`accepts_goals:true`、
`state.status==1`（Tracking）及 frame/session 匹配，才接受请求。
HTTP 服务不判断几何可达性；最终导航运行时仍会执行地形/规划/控制检查。

| 状态码 | 意义 |
|---|---|
| 202 | 已写入信箱，不表示导航已接收、更不表示到达 |
| 400 | 字段集合、数值、长度、JSON 等非法；部分快照解析失败也走该路径 |
| 403 | 自定义头/内容类型/Transfer-Encoding/Origin 不符合 |
| 409 | 当前模式、定位新鲜度、参考系或 session 不允许 |
| 503 | 快照/信箱文件 I/O 不可用 |

服务生成单调递增 task_id 字符串、Unix `issued_ms` 与 300 秒 `expires_ms`，
同目录临时文件原子替换 `<snapshot>.goal.json`。后写覆盖，单操作者模型。
导航 `GoalMailbox::poll(path,state,wall_ms,now_ns)` 由决策线程消费，将墙钟请求换成
短期单调 lease；启动前签发或超过 30 秒未消费的请求拒绝，任务最多 300 秒。
已接管后取消、过期、损坏或会话变化保持 Hold，不恢复后端旧任务。

通过 `GET /api/snapshot` 的 `goal.task_id/status` 观察消费情况：idle、accepted、
cancelled、expired、rejected、session_changed；disabled 不接收目标，stopped 为仿真停止。
使用前先读当前快照，将 session/frame 原样放入请求；不要复用手册示例值。

```bash
curl -s http://127.0.0.1:8080/api/snapshot
# request.json 根据上一条响应的 session/frame 构造。
curl -i http://127.0.0.1:8080/api/goal \
  -H 'Content-Type: application/json' -H 'X-Pure-Nav: 1' \
  --data-binary @request.json
```

### 8.4 参数表单读取模型

固定白名单位于 `parameters.CONFIGS`，API 返回当前列表，客户端不应硬编码文件数。
包含导航/驱动/SLAM/规划/控制/占据/自瞄四种检测/跟踪/解算/进程/UI/仿真。
没有任意路径读取或模型二进制上传接口。

`GET /api/parameters?id=onnxruntime` 示例结构：

```json
{
  "id":"onnxruntime",
  "content":"原 YAML 文本，含注释",
  "revision":"原始文件字节的 SHA256",
  "fields":[{
    "id":"[\"input_width\"]", "path":["input_width"],
    "label":"模型输入宽度", "group":"基本参数", "type":"integer",
    "value":640, "unit":"", "help":"", "readonly":false
  }]
}
```

字段 type 为 boolean/integer/number/string/vector/list；枚举字段可含
`options:[{value,label}]`。field.id 是 path 数组序列化的 JSON 字符串，嵌套字段例
`["algorithms","detector"]`。使用读取结果的 ID、类型和 options，不自行生成显示字段。
`algorithm/version` 只读；YAML 别名、重复键、过深结构或不支持的混合序列会拒绝。

### 8.5 参数校验、保存和冲突

请求恰好是下列一种形状，values/content 不能同时出现：

```json
{"id":"onnxruntime","values":{"[\"num_threads\"]":4},"revision":"读取时的 SHA256"}
```

旧工具可用 `{"id":"...","content":"完整 YAML","revision":"..."}`。
values 按原语法树位置替换改动值，保留其余注释/排版；修改列表长度可能改成行内表示。
结果由真实 C++ 配置加载器校验，不打开设备或初始化推理模型。

| 状态码 / 字段 | 规则 |
|---|---|
| 200 / valid | 通过语法、表单与原生模块配置校验 |
| saved | validate 恒 false；save 仅内容确有变化时为 true，无变化不备份 |
| diff | 当前文本到候选文本的 unified diff |
| revision | 未保存时保留请求版本，保存成功返回新 SHA256 |
| backup | 有改动且保存成功时出现，相对仓库的备份文件路径 |
| 400 | 参数结构、类型、范围、只读、未知字段、配置归属等无效 |
| 403 | 请求头/Origin 不符合 |
| 409 | revision 过期或校验期间文件被改动，需重新读取合并 |
| 503 | 校验程序缺失/超时、I/O 或备份失败、参数服务未启用 |

原文件最大 256 KiB；HTTP JSON 传输体上限为 `6*256KiB+4096`，用于容纳转义。
固定路径不得被符号链接或硬链接重定向。保存先校验同目录临时文件，再备份至
`run/parameter_backups/<id>-<time_ns>.yaml`，保留权限后原子替换。备份不自动清理。
服务内保存串行化；外部编辑器不受该锁控制，revision/再次比对用于检测冲突。

**保存不热更新已有工厂或进程，不自动重启。** UI 地址/端口也需重启生效。
客户端应展示 diff、结果和冲突，不能把 200 saved:false 当作已应用到运行中的设备。

### 8.6 可复用的 Python 接入接口

这些是源码级嵌入接口，不作为稳定 wheel 分发；导入路径为 `src/ui/web`。

| API | 参数与行为 |
|---|---|
| `server.load_snapshot(path: Path)` | 有界读取/解析版本 1，加 age_ms/stale；I/O 或格式错抛异常 |
| `server.access_urls(host,port)` | 返回可访问 URL；0.0.0.0 时枚举本机 IPv4 和回环 |
| `server.Handler(...,snapshot,parameters=None)` | HTTP handler；不传 ParameterStore 时参数接口 503 |
| `ParameterStore(root=ROOT,validator=None)` | 仓库路径和原生校验器；默认 `bin/pure_nav_config_check` |
| `catalog()/target(key)/read(key)` | 文件清单、已检查固定路径、内容+版本+公开字段 |
| `update(request,save=False)` | 校验或保存，返回 HTTP 路由使用的响应 dict；ConflictError 表示版本冲突 |
| `revision(raw)` | SHA256 原字节，不对重新序列化的 YAML 求摘要 |
| `fields_from_yaml(content,kind)` | 含源码定位的内部表单字段；不直接当外部 API 返回 |
| `public_fields(content,kind)` | 去除内部定位信息，供客户端使用 |
| `patch_fields(content,kind,values)` | 严格检查值并局部替换，返回新 YAML 文本 |

完整源码签名与 docstring 在 Python 符号附录。独立启动不需要快照已经存在：

```bash
python3 src/ui/web/server.py --snapshot run/navigation.json --host 127.0.0.1 --port 8080
```
