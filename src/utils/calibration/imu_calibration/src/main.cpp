#include <chrono>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "imu_calibration/calibrator.hpp"

namespace {
  std::string timestamp(bool utc) {
    const auto now = std::chrono::system_clock::now();
    const auto seconds = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    if (utc) {
      ::gmtime_r(&seconds, &tm);
    } else {
      ::localtime_r(&seconds, &tm);
    }
    std::ostringstream text;
    text << std::put_time(&tm, utc ? "%Y-%m-%dT%H:%M:%S" : "%Y%m%d_%H%M%S");
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                        now.time_since_epoch())
                        .count()
                  % 1000000;
    text << (utc ? '.' : '_') << std::setw(6) << std::setfill('0') << us;
    if (utc) {
      text << 'Z';
    }
    return text.str();
  }
  std::string trim(const std::string& text) {
    const auto start = text.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) {
      return "";
    }
    return text.substr(start, text.find_last_not_of(" \t\r\n") - start + 1);
  }
  void usage() {
    std::cout
        << "用法: imu_calibration_cli [--input samples.csv|-] [--output "
           "result.yaml]\n"
           "                           [--config settings.yaml] [--frame-id "
           "imu]\n"
           "纯 C++ 六面标定，无 ROS 依赖。默认从 stdin 读取 "
           "CSV，可接实时数据管道。\n"
           "CSV: "
           "timestamp,ax,ay,az,gx,gy,gz；时间为正且递增的秒，m/s²、rad/s。\n"
           "可省略表头；支持空行及 # 注释。六面完成后自动求解、保存并退出。\n";
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    std::string input = "-", output, config, frame_id = "imu";
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        usage();
        return 0;
      }
      if (arg != "--input" && arg != "--output" && arg != "--config"
          && arg != "--frame-id") {
        throw std::invalid_argument("未知参数: " + arg);
      }
      if (++i == argc || std::string(argv[i]).empty()) {
        throw std::invalid_argument("参数缺少值: " + arg);
      }
      if (arg == "--input") {
        input = argv[i];
      } else if (arg == "--output") {
        output = argv[i];
      } else if (arg == "--config") {
        config = argv[i];
      } else {
        frame_id = argv[i];
      }
    }
    imu_calibration::Settings settings;
    if (!config.empty()) {
      settings = imu_calibration::Settings::from_yaml(YAML::LoadFile(config));
    }
    imu_calibration::Calibrator calibrator(settings);
    if (output.empty()) {
      output = "imu_calibration_" + timestamp(false) + ".yaml";
    }
    if (output == "~" || output.rfind("~/", 0) == 0) {
      const char* home = std::getenv("HOME");
      if (!home) {
        throw std::invalid_argument(
            "HOME is not set; use an absolute --output");
      }
      output.replace(0, 1, home);
    }
    const auto output_path = std::filesystem::absolute(output);
    if (output_path.filename().empty() || output_path.filename() == "."
        || output_path.filename() == "..") {
      throw std::invalid_argument("--output must include a filename");
    }
    std::ifstream file;
    std::istream* stream = &std::cin;
    if (input != "-") {
      file.open(input);
      if (!file) {
        throw std::runtime_error("无法打开输入: " + input);
      }
      stream = &file;
    }
    std::cerr
        << "任意顺序让 +X/-X/+Y/-Y/+Z/-Z 轴向上；每面等待 "
        << settings.still_duration << "s 后采样至少 "
        << settings.sample_duration << "s / " << settings.min_samples
        << " 点。\n"
        << "陀螺仪仅标定零偏，比例系数输出 [1,1,1]，scale_calibrated=false。\n"
        << "结果输出: " << output_path << '\n';
    std::string line;
    std::size_t line_number = 0;
    bool first_data_line = true;
    while (std::getline(*stream, line)) {
      ++line_number;
      line = trim(line);
      if (line.empty() || line.front() == '#') {
        continue;
      }
      if (first_data_line && line == "timestamp,ax,ay,az,gx,gy,gz") {
        first_data_line = false;
        continue;
      }
      first_data_line = false;
      std::array<double, 7> values{};
      std::size_t begin = 0;
      try {
        for (std::size_t i = 0; i < values.size(); ++i) {
          const auto end = line.find(',', begin);
          if ((i < 6 && end == std::string::npos)
              || (i == 6 && end != std::string::npos)) {
            throw std::invalid_argument("必须恰好包含 7 列");
          }
          const std::string cell = trim(
              line.substr(begin, end == std::string::npos ? end : end - begin));
          std::size_t used = 0;
          values[i] = std::stod(cell, &used);
          if (used != cell.size()) {
            throw std::invalid_argument("列中含非数值字符");
          }
          begin = end == std::string::npos ? line.size() : end + 1;
        }
      } catch (const std::exception& error) {
        throw std::runtime_error("CSV 第 " + std::to_string(line_number)
                                 + " 行格式错误: " + error.what());
      }
      const auto event = calibrator.add(
          values[0], {values[1], values[2], values[3]},
          {values[4], values[5], values[6]}, frame_id);
      if (event) {
        std::cerr << event->message << '\n';
        if (event->kind == imu_calibration::EventKind::completed) {
          std::cerr << "剩余面: " << calibrator.remaining_faces() << '\n';
        }
      }
      if (calibrator.completed_count() != 6) {
        continue;
      }
      auto result = calibrator.solve();
      result["source"] = input == "-"
                           ? "stdin"
                           : std::filesystem::absolute(input).string();
      result["created_at"] = timestamp(true);
      if (!result["quality"]["noise_density_reliable"].as<bool>()) {
        std::cerr << "采样间隔抖动超过 10%，噪声密度仅供参考。\n";
      }
      for (;;) {
        try {
          std::filesystem::create_directories(output_path.parent_path());
          imu_calibration::write_result(output_path, result);
          break;
        } catch (const std::exception& error) {
          std::cerr << "保存失败: " << error.what()
                    << "；请修复目录权限/磁盘空间，5 秒后重试。\n";
          std::this_thread::sleep_for(std::chrono::seconds(5));
        }
      }
      std::cerr << "六面标定完成，YAML 已保存: " << output_path
                << "；重力模长 RMS="
                << result["quality"]["gravity_norm_rms"].as<double>()
                << " m/s²。\n";
      return 0;
    }
    if (stream->bad()) {
      throw std::runtime_error("读取输入失败");
    }
    std::cerr << "输入结束，标定未完成 (" << calibrator.completed_count()
              << "/6)，未写入结果。待采集: " << calibrator.remaining_faces()
              << '\n';
    return 2;
  } catch (const std::exception& error) {
    std::cerr << "IMU 标定失败，未保存完整结果: " << error.what() << '\n';
    return 1;
  }
}
