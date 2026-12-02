#pragma once

#include <sys/types.h>

#include <filesystem>
#include <string>
#include <vector>

namespace pure::app {

  /// @brief 一个常驻子进程的启动参数与进程组标识。
  struct Process {
    std::string name;               ///< 日志和配置中的进程名称。
    std::vector<std::string> args;  ///< 可执行文件及参数，不经 shell 展开。
    pid_t pid{-1};                  ///< 进程组首进程编号，未启动时为 -1。
  };

  /// @brief 在启动前校验所有启用进程，解析可执行文件和配置的绝对路径。
  /// @param path 总进程配置文件。
  std::vector<Process> loadProcesses(const std::filesystem::path& path);

  /// @brief 启动独立进程组，记录其首进程编号。
  /// @param process 已校验的启动参数。
  void startProcess(Process& process);

  /// @brief 非阻塞检查常驻进程是否退出，发现退出或回收错误时返回 true。
  /// @param processes 当前进程组列表。
  bool processExited(const std::vector<Process>& processes);

  /// @brief 逆序请求退出，超时强制结束并回收进程组，允许重复调用。
  /// @param processes 退出后将已启动条目的 pid 重置为 -1。
  void stopProcesses(std::vector<Process>& processes);

}  // namespace pure::app
