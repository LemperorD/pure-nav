# 通用 YAML 配置

链接 `pure_nav_config`，包含 `config/yaml.hpp`，使用 `pure::common::config`。
应用、驱动、SLAM、规划和控制共用同一读取工具，不依赖导航算法。

- `load(path)`：读取映射，递归拒绝重复键，并在错误中保留文件路径。
- `keys(node, allowed, context)`：检查允许的字段。
- `value<T>`、`number`、`count`：读取标量、有限正数/非负数及正整数。
- `version(node)`：版本号可省略；显式提供时必须为 1。
- `resolve(file, name)`：数据路径相对所属 YAML，空路径保持为空。
- `moduleFile(directory, filename)`：检查模块自身固定目录中的参数文件。

本工具不猜测算法或在工作目录中递归搜索同名文件。模块负责提供其自身目录，
应用负责选择模块及传递运行模式、地图等业务数据；算法参数文件路径不进入进程配置。
