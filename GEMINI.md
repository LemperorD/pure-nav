# GEMINI.md

仓库开发规范见 [AGENT.md](AGENT.md)，项目入口见 [README.md](README.md)。

**修改或排查 SLAM、雷达驱动、时间同步、录包、调参相关代码/配置前，必须先读
[SLAM 实车调试经验](assets/docs/guides/SLAM_DEBUGGING.md)。** 其中记录了雷达频率实测、
实验数据录制、雷达/上位机 PTP 时间同步，以及赛场关闭 WiFi/NTP 自动校时的原因。

每次完成 SLAM 相关排查或修复后，把新的 bug 结论、排查路径和验证证据补充到该文档，不要只停留在对话中。
