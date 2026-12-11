# Super-LIO

本模块使用 [Super-LIO](https://arxiv.org/abs/2509.05723) 发布的 ESKF 与 OctVox。
OctVox 维护每个主格内的八个子体素代表点，按预计算顺序查询近邻，点面残差用于
扫描末端的误差状态更新。固定外参、输入同步与地图读写由公共 SLAM 产品管理。

[原生配置](../../../../config/slam/superlio.yaml) ·
[紧凑地图建模](../../../../assets/docs/slam-algorithms/SUPER_LIO.md) · [许可证](LICENSE)
