#pragma once

#include <filesystem>
#include <functional>

namespace pure::ui {
  /**
   * @brief 在主线程运行 Pangolin 三维点云、定位及规划调试窗口。
   * @param snapshot 版本 1 JSON 文件，与 Web 端共用；每 200 ms 读取。
   * @param stop_requested 外部服务退出检测，主线程每帧调用；空回调忽略。
   * @return 正常关闭返回 0；窗口创建失败等异常交给进程入口处理。
   * @note 鼠标拖动旋转/平移，滚轮缩放；面板支持图层、跟随与暂停。
   */
  int runViewer(const std::filesystem::path& snapshot,
                const std::function<bool()>& stop_requested = {});
  bool viewerInterrupted() noexcept;
}  // namespace pure::ui
