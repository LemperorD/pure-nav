#include "log/log.hpp"
#include "serial_driver.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace pure::driver {
  namespace {
    speed_t baudRate(unsigned baud) {
      switch (baud) {
        case 9600:
          return B9600;
        case 19200:
          return B19200;
        case 38400:
          return B38400;
        case 57600:
          return B57600;
        case 115200:
          return B115200;
        case 230400:
          return B230400;
        case 460800:
          return B460800;
        case 921600:
          return B921600;
        default:
          throw std::invalid_argument("unsupported serial baud rate");
      }
    }
    std::uint64_t nowNs() {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
                 std::chrono::steady_clock::now().time_since_epoch())
          .count();
    }
  }  // namespace
  SerialDriver::SerialDriver(SerialConfig config) : config_(std::move(config)) {
  }
  SerialDriver::~SerialDriver() {
    stop();
    release();
  }
  void SerialDriver::release() noexcept {
    tx_.reset();
    rx_.reset();
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }
  void SerialDriver::init() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    if (running_ || worker_.joinable()) {
      throw std::logic_error("stop serial driver before init");
    }
    release();
    const auto speed = baudRate(config_.baud);
    fd_ = ::open(config_.device.c_str(),
                 O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(),
                              "open serial device");
    }
    try {
      termios settings{};
      if (::tcgetattr(fd_, &settings) != 0) {
        throw std::system_error(errno, std::generic_category(), "tcgetattr");
      }
      ::cfmakeraw(&settings);
      settings.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
      settings.c_cflag |= CS8 | CLOCAL | CREAD;
      settings.c_cc[VMIN] = 0;
      settings.c_cc[VTIME] = 0;
      if (::cfsetispeed(&settings, speed) != 0
          || ::cfsetospeed(&settings, speed) != 0
          || ::tcsetattr(fd_, TCSANOW, &settings) != 0) {
        throw std::system_error(errno, std::generic_category(),
                                "configure serial");
      }
      rx_ = std::make_unique<common::SharedRingBuffer<SerialMessage>>(
          config_.shmName, config_.capacity, true);
      tx_ = std::make_unique<common::SharedRingBuffer<SerialMessage>>(
          config_.shmName + "_tx", config_.capacity, true);
      frequency_.reset();
    } catch (...) {
      release();
      throw;
    }
  }
  void SerialDriver::start() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    if (running_) {
      return;
    }
    if (fd_ < 0 || !rx_ || !tx_ || worker_.joinable()) {
      throw std::logic_error("initialize serial driver before start");
    }
    frequency_.reset();
    running_ = true;
    try {
      worker_ = std::thread(&SerialDriver::run, this);
    } catch (...) {
      running_ = false;
      throw;
    }
  }
  void SerialDriver::stop() {
    std::lock_guard<std::mutex> lock(lifecycle_);
    running_ = false;
    if (worker_.joinable()) {
      worker_.join();
    }
  }
  void SerialDriver::run() noexcept {
    try {
      SerialMessage pending{};
      std::size_t offset = 0;
      while (running_) {
        if (offset >= pending.size) {
          std::uint64_t missed = 0;
          if (tx_->read(pending, &missed)) {
            if (missed) {
              throw std::runtime_error("serial transmit ring overflow");
            }
            if (pending.size > pending.bytes.size()) {
              throw std::runtime_error("invalid serial transmit length");
            }
            offset = 0;
          }
        }
        pollfd descriptor{
            fd_,
            static_cast<short>(POLLIN | (offset < pending.size ? POLLOUT : 0)),
            0};
        const int result = ::poll(&descriptor, 1, 10);
        if (result < 0) {
          if (errno == EINTR) {
            continue;
          }
          throw std::system_error(errno, std::generic_category(),
                                  "serial poll");
        }
        if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
          throw std::runtime_error("serial device disconnected");
        }
        if (descriptor.revents & POLLIN) {
          SerialMessage message{};
          const auto count = ::read(fd_, message.bytes.data(),
                                    message.bytes.size());
          if (count > 0) {
            message.size = static_cast<std::uint32_t>(count);
            message.timestampNs = nowNs();
            rx_->write(message);
            frequency_.tick();
          } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
            throw std::system_error(errno, std::generic_category(),
                                    "serial read");
          }
        }
        if (descriptor.revents & POLLOUT) {
          const auto count = ::write(fd_, pending.bytes.data() + offset,
                                     pending.size - offset);
          if (count > 0) {
            offset += static_cast<std::size_t>(count);
          } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
            throw std::system_error(errno, std::generic_category(),
                                    "serial write");
          }
        }
      }
    } catch (const std::exception& error) {
      PN_LOG_ERROR("serial_driver", "SerialDriver: ", error.what());
    }
    running_ = false;
  }
  core::DriverModule SerialDriver::module() const noexcept {
    return core::DriverModule::kSerial;
  }
  bool SerialDriver::running() const noexcept {
    return running_.load();
  }
  double SerialDriver::getFreq() const noexcept {
    return running() ? frequency_.get() : 0;
  }
  const std::string& SerialDriver::sharedMemoryName() const noexcept {
    return config_.shmName;
  }
}  // namespace pure::driver
