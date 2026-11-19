#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

#include "app_common/driver_config.hpp"
#include "livox_driver/livox_driver.hpp"
#include "log/log.hpp"

namespace {
  volatile std::sig_atomic_t stopping = 0;

  void onSignal(int) {
    stopping = 1;
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    pure::common::log::configureFromEnvironment("driver");
    std::filesystem::path path = PURE_NAV_DRIVER_CONFIG;
    bool check = false;
    std::vector<std::pair<std::string, std::string>> overrides;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout << "Usage: pure_nav_driver_process [--config driver.yaml] "
                     "[--check-config]\n";
        return 0;
      }
      if (arg == "--check-config") {
        check = true;
      } else if (arg == "--config" && i + 1 < argc) {
        path = argv[++i];
      } else if ((arg == "--livox" || arg == "--serial" || arg == "--hik"
                  || arg == "--baud" || arg == "--livox-shm"
                  || arg == "--serial-shm")
                 && i + 1 < argc) {
        overrides.emplace_back(arg, argv[++i]);
      } else {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
    }

    auto config = pure::app::loadDriverConfig(path);
    // 命令行覆盖用于调试和部署，日常启动只读取配置文件。
    for (const auto& entry : overrides) {
      if (entry.first == "--livox" || entry.first == "--serial"
          || entry.first == "--hik") {
        config.use_livox = config.use_serial = config.use_hik = false;
        break;
      }
    }
    for (const auto& [option, value] : overrides) {
      if (option == "--livox") {
        config.use_livox = true;
        config.livox.config_path = value;
      } else if (option == "--hik") {
        config.use_hik = true;
        config.hik = pure::driver::loadHikConfig(value);
      } else if (option == "--serial") {
        config.use_serial = true;
        config.serial.device = value;
      } else if (option == "--livox-shm") {
        config.livox.shm_name = value;
      } else if (option == "--serial-shm") {
        config.serial.shmName = value;
      } else if (option == "--baud") {
        std::size_t used = 0;
        const auto rate = std::stoul(value, &used);
        if (used != value.size()
            || (rate != 9600 && rate != 19200 && rate != 38400 && rate != 57600
                && rate != 115200 && rate != 230400)) {
          throw std::invalid_argument("unsupported serial baud");
        }
        config.serial.baud = static_cast<unsigned>(rate);
      }
    }

    if (check) {
      std::cout << "driver config valid; livox=" << config.use_livox
                << " serial=" << config.use_serial << " hik=" << config.use_hik
                << '\n';
      return 0;
    }

    const auto& livox = config.livox;
    const auto& serial = config.serial;
    const bool useLivox = config.use_livox;
    const bool useSerial = config.use_serial;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    std::vector<std::unique_ptr<pure::core::IDriver>> drivers;
    if (config.use_hik) {
      pure::driver::HikDriverFactory factory([camera = config.hik] {
        return std::make_unique<pure::driver::HikDriver>(camera);
      });
      drivers.push_back(factory.createTypedProduct());
    }
    if (useLivox) {
      pure::driver::LivoxDriverFactory factory([livox] {
        return std::make_unique<pure::driver::LivoxDriver>(livox);
      });
      drivers.push_back(factory.createTypedProduct());
    }
    if (useSerial) {
      pure::driver::SerialDriverFactory factory([serial] {
        return std::make_unique<pure::driver::SerialDriver>(serial);
      });
      drivers.push_back(factory.createTypedProduct());
    }

    for (auto& driver : drivers) {
      driver->init();
    }

    for (auto& driver : drivers) {
      driver->start();
    }
    PN_LOG_INFO("driver", "started drivers=", drivers.size());

    while (!stopping) {
      for (const auto& driver : drivers) {
        if (!driver->running()) {
          throw std::runtime_error("driver stopped unexpectedly");
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    for (auto iterator = drivers.rbegin(); iterator != drivers.rend();
         ++iterator) {
      (*iterator)->stop();
    }
    PN_LOG_INFO("driver", "drivers stopped");
    return 0;
  } catch (const std::exception& error) {
    PN_LOG_ERROR("driver", "driver process: ", error.what());
    return 1;
  }
}
