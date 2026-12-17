#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <iostream>

#include "simulation/bridge/autoaim_simulation.hpp"
#include "test_check.hpp"

int main() {
  const auto directory = std::filesystem::temp_directory_path()
                       / ("pure-nav-autoaim-lidar-simulation-"
                          + std::to_string(getpid()));
  try {
    using namespace pure;
    auto config = simulation::loadAutoAimSimulationConfig(
        PURE_NAV_SIM_AIM_CONFIG);
    config.dropout_start_s = .8;
    config.dropout_duration_s = .8;
    config.lidar_assist = true;
    config.lidar_noise_m = .02;
    config.lidar_delay_s = .08;
    simulation::GazeboSim sim(simulation::loadConfig(PURE_NAV_SIM_GZ_CONFIG));
    sim.init();
    sim.start();
    for (int i = 0; i < 1000; ++i) {
      sim.step();
    }
    const auto snapshot = directory / "aim.json";
    simulation::AutoAimSimulation aim(config, sim, snapshot);
    bool assisted = false, valid_during_dropout = true, recovered = false;
    int assisted_frames = 0, obstacle_frames = 0;
    double tail_error = 0;
    for (int tick = 0; tick < 140; ++tick) {
      core::DataHeader header{1000000000LL + tick * 20000000LL,
                              static_cast<std::uint64_t>(tick + 1), 42,
                              core::Frame::kMap};
      aim.update(header);
      const auto data = YAML::LoadFile(snapshot.string());
      CHECK(data["source"].as<std::string>() == "simulation_virtual_camera");
      CHECK(data["image"]["session"].as<int>() == 42);
      CHECK(data["oracle"]["time_s"].as<double>() >= 0);
      const bool dropout_sample = tick > 60 && tick < 78;
      if (dropout_sample) {
        if (data["prediction"]["lidar_assisted"].as<bool>()) {
          ++assisted_frames;
        }
        if (data["lidar_obstacles"].size() > 0) {
          ++obstacle_frames;
        }
        if (data["solution"]["status"].as<int>() != 1) {
          valid_during_dropout = false;
        }
        assisted = assisted
                || (data["prediction"]["lidar_assisted"].as<bool>()
                    && data["prediction"]["tracking"].as<int>() == 3);
      }
      if (tick > 90 && data["solution"]["status"].as<int>() == 1) {
        recovered = true;
      }
      if (tick > 110) {
        tail_error = std::max(tail_error, aim.angularError());
      }
      for (int i = 0; i < 20; ++i) {
        sim.step();
      }
    }
    CHECK(assisted);
    CHECK(valid_during_dropout);
    CHECK(assisted_frames >= 15);
    CHECK(obstacle_frames >= 15);
    CHECK(recovered);
    CHECK(aim.validSolutions() > 120);
    CHECK(tail_error < .12);
    aim.stop({4000000000LL, 141, 42, core::Frame::kCamera});
    const auto terminal = YAML::LoadFile(snapshot.string());
    CHECK(terminal["solution"]["status"].as<int>() == 0);
    CHECK(terminal["prediction"]["points"].size() == 0);
    sim.stop();
    std::cout << "autoaim lidar: assisted frames=" << assisted_frames
              << ", obstacle frames=" << obstacle_frames
              << ", final angular error=" << aim.angularError() << " rad\n";
    std::filesystem::remove_all(directory);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    std::filesystem::remove_all(directory);
    return 1;
  }
}
