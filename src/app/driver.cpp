#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "livox_driver/livox_driver.hpp"
#include "serial_driver.hpp"

namespace {
  volatile std::sig_atomic_t stopping = 0;
  void onSignal(int) {
    stopping = 1;
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    pure::driver::LivoxConfig livox;
    pure::driver::SerialConfig serial;
    bool useLivox = false, useSerial = false;
    for (int i = 1; i < argc; ++i) {
      const std::string argument = argv[i];
      if (argument == "--help") {
        std::cout
            << "Usage: pure_nav_driver_process [--livox SDK.json] [--serial "
               "DEVICE]\n"
               "  [--baud RATE] [--livox-shm /NAME] [--serial-shm /NAME]\n";
        return 0;
      }
      if (i + 1 >= argc) {
        throw std::invalid_argument("missing value: " + argument);
      }
      const std::string value = argv[++i];
      if (argument == "--livox") {
        useLivox = true;
        livox.config_path = value;
      } else if (argument == "--serial") {
        useSerial = true;
        serial.device = value;
      } else if (argument == "--livox-shm") {
        livox.shm_name = value;
      } else if (argument == "--serial-shm") {
        serial.shmName = value;
      } else if (argument == "--baud") {
        std::size_t used = 0;
        const auto rate = std::stoul(value, &used);
        if (used != value.size() || rate > 230400) {
          throw std::invalid_argument("invalid baud");
        }
        serial.baud = static_cast<unsigned>(rate);
      } else {
        throw std::invalid_argument("unknown option: " + argument);
      }
    }
    if (!useLivox && !useSerial) {
      throw std::invalid_argument("select --livox and/or --serial; see --help");
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::vector<std::unique_ptr<pure::core::IDriver>> drivers;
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
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "driver process: " << error.what() << '\n';
    return 1;
  }
}
