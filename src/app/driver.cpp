#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

#include "app_common/driver_config.hpp"
#include "livox_driver/livox_driver.hpp"
#include "app_common/app_options.hpp"

namespace {
  using Drivers = std::vector<std::unique_ptr<pure::core::IDriver>>;
  struct Options {
    pure::app::DriverConfig config;
    bool help{false};
    bool check{false};
  };
  Options loadOptions(int argc, char** argv);
  Drivers initModules(const pure::app::DriverConfig& config);
}  // namespace

int main(int argc, char** argv) {
  try {
    auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    const auto& config = options.config;
    if (options.check) {
      std::cout << "driver config valid; livox=" << config.use_livox
                << " serial=" << config.use_serial << " hik=" << config.use_hik
                << '\n';
      return 0;
    }

    pure::app::configureAppLogging("driver");
    PN_LOG_DEBUG("driver", "livox=", config.use_livox, " serial=", config.use_serial,
                 " hik=", config.use_hik, " baud=", config.serial.baud);
    pure::app::installStopHandlers();
    auto drivers = initModules(config);
    for (auto& driver : drivers) {
      driver->init();
    }

    for (auto& driver : drivers) {
      driver->start();
    }
    PN_LOG_INFO("driver", "started drivers=", drivers.size());

    while (!pure::app::stopping) {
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

namespace {
  Options loadOptions(int argc, char** argv) {
    const auto args = pure::app::parseAppArguments(argc, argv, PURE_NAV_DRIVER_CONFIG,
        "pure_nav_driver_process [--config driver.yaml] [--check-config]",
        {"--livox", "--serial", "--hik", "--baud", "--livox-shm", "--serial-shm"});
    if (args.help) {
      return {{}, true, false};
    }
    auto config = pure::app::loadDriverConfig(args.path);
    const auto& overrides = args.overrides;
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
        if (used != value.size() || rate > 0xFFFFFFFFul
            || !pure::driver::isValidSerialBaud(static_cast<unsigned>(rate))) {
          throw std::invalid_argument("unsupported serial baud");
        }
        config.serial.baud = static_cast<unsigned>(rate);
      }
    }

    return {std::move(config), false, args.check};
  }

  Drivers initModules(const pure::app::DriverConfig& config) {
    const auto& livox = config.livox;
    const auto& serial = config.serial;
    const bool useLivox = config.use_livox;
    const bool useSerial = config.use_serial;
    Drivers drivers;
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

    return drivers;
  }
}  // namespace
