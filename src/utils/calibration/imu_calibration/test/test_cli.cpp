#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace fs = std::filesystem;
namespace {
  void check(bool condition, const char* message) {
    if (!condition) {
      throw std::runtime_error(message);
    }
  }
  int run(const char* executable, const fs::path& input, const fs::path& output,
          const fs::path& config, const fs::path& log, bool retry = false) {
    const pid_t pid = ::fork();
    if (pid < 0) {
      throw std::runtime_error("fork failed");
    }
    if (pid == 0) {
      const int fd = ::open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
      if (fd < 0 || ::dup2(fd, STDERR_FILENO) < 0) {
        ::_exit(126);
      }
      ::close(fd);
      ::execl(executable, executable, "--input", input.c_str(), "--output",
              output.c_str(), "--config", config.c_str(), "--frame-id",
              "test_imu", static_cast<char*>(nullptr));
      ::_exit(127);
    }
    if (retry) {
      bool failed_save = false;
      for (int i = 0; i < 500; ++i) {
        std::ifstream file(log);
        const std::string text((std::istreambuf_iterator<char>(file)), {});
        if (text.find("保存失败") != std::string::npos) {
          failed_save = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      // Always unblock before checking, so a failed assertion cannot orphan the
      // child.
      fs::remove(output);
      if (!failed_save) {
        ::kill(pid, SIGTERM);
        int status;
        ::waitpid(pid, &status, 0);
        throw std::runtime_error("save failure was not reported");
      }
    }
    int status = 0;
    if (::waitpid(pid, &status, 0) != pid || !WIFEXITED(status)) {
      throw std::runtime_error("CLI process failed");
    }
    return WEXITSTATUS(status);
  }
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  const auto dir = fs::temp_directory_path()
                 / ("imu_calib_cli_test_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  try {
    const auto config = dir / "config.yaml", input = dir / "samples.csv";
    const auto output = dir / "result.yaml", log = dir / "log.txt";
    std::ofstream(config)
        << "still_duration: 0.1\nsample_duration: 0.3\nmin_samples: 25\n";
    std::ofstream data(input);
    data.precision(17);
    data << "# fixture\ntimestamp,ax,ay,az,gx,gy,gz\n";
    const double bias[3] = {0.1, -0.15, 0.2}, scale[3] = {1.02, 0.98, 1.03};
    double t = 1;
    for (int face = 0; face < 6; ++face) {
      for (int i = 0; i < 100; ++i) {
        data << (t += 0.01);
        for (int axis = 0; axis < 3; ++axis) {
          const double truth = axis == face / 2
                                 ? (face % 2 ? -9.80665 : 9.80665)
                                 : 0;
          data << ','
               << (truth + 0.002 * std::sin(i + axis)) / scale[axis]
                      + bias[axis];
        }
        data << ",0.01,-0.02,0.005\n";
      }
    }
    data.close();
    // Atomic save fails on a directory destination, then timer retry succeeds.
    fs::create_directory(output);
    check(run(argv[1], input, output, config, log, true) == 0,
          "complete CLI failed");
    const auto result = YAML::LoadFile(output.string());
    check(result["complete"].as<bool>()
              && result["frame_id"].as<std::string>() == "test_imu",
          "missing metadata");
    for (int i = 0; i < 3; ++i) {
      check(std::abs(result["accelerometer"]["bias"][i].as<double>() - bias[i])
                < 0.002,
            "bias mismatch");
      check(
          std::abs(result["accelerometer"]["scale"][i].as<double>() - scale[i])
              < 0.001,
          "scale mismatch");
    }
    check(!result["gyroscope"]["scale_calibrated"].as<bool>(),
          "gyro scale flag");
    const auto malformed = dir / "bad.csv", missing = dir / "missing.yaml";
    std::ofstream(malformed) << "1,2,3\n";
    check(run(argv[1], malformed, missing, config, log) == 1,
          "malformed CSV accepted");
    check(!fs::exists(missing), "malformed input produced output");
    const auto incomplete = dir / "incomplete.csv";
    std::ofstream(incomplete) << "1,0,0,9.80665,0,0,0\n";
    check(run(argv[1], incomplete, missing, config, log) == 2,
          "incomplete CSV succeeded");
    check(!fs::exists(missing), "incomplete input produced output");
    // Invalid input must also preserve an existing result.
    check(run(argv[1], malformed, output, config, log) == 1,
          "malformed overwrite succeeded");
    check(YAML::LoadFile(output.string())["complete"].as<bool>(),
          "existing result was modified");
    for (const auto& entry : fs::directory_iterator(dir)) {
      check(entry.path().filename().string().rfind(".imu_calib_", 0) != 0,
            "temporary file leaked");
    }
    fs::remove_all(dir);
    std::cout << "CLI integration passed: six faces, YAML, retry, "
                 "malformed/incomplete input\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << "; artifacts: " << dir << '\n';
    return 1;
  }
}
