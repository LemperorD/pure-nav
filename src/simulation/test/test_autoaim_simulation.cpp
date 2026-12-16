#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <iostream>

#include "simulation/bridge/autoaim_simulation.hpp"
#include "test_check.hpp"

int main() {
  const auto directory =
      std::filesystem::temp_directory_path() /
      ("pure-nav-autoaim-simulation-" + std::to_string(getpid()));
  try {
    using namespace pure;
    auto config =
        simulation::loadAutoAimSimulationConfig(PURE_NAV_SIM_AIM_CONFIG);
    config.dropout_start_s = .8;
    config.dropout_duration_s = .8;
    simulation::GazeboSim sim(simulation::loadConfig(PURE_NAV_SIM_GZ_CONFIG));
    sim.init();
    sim.start();
    for (int i = 0; i < 1000; ++i) sim.step();
    const auto start = sim.state().pose.position;
    const auto snapshot = directory / "aim.json";
    simulation::AutoAimSimulation aim(config, sim, snapshot);
    sim.setVelocity({.08, 0, 0}, {0, 0, .05});
    bool detected = false, lost = false, recovered = false;
    double tail_error = 0;
    for (int tick = 0; tick < 140; ++tick) {
      core::DataHeader header{1000000000LL + tick * 20000000LL,
                              static_cast<std::uint64_t>(tick + 1), 42,
                              core::Frame::kMap};
      aim.update(header);
      const auto data = YAML::LoadFile(snapshot.string());
      CHECK(data["source"].as<std::string>() == "simulation_virtual_camera");
      CHECK(data["image"]["session"].as<int>() == 42);
      if (tick < 35 && data["solution"]["status"].as<int>() == 1)
        detected = true;
      if (tick > 60 && tick < 77 && data["solution"]["status"].as<int>() != 1 &&
          data["prediction"]["points"].size() == 0)
        lost = true;
      if (tick > 90 && data["solution"]["status"].as<int>() == 1)
        recovered = true;
      if (tick > 110) tail_error = std::max(tail_error, aim.angularError());
      for (int i = 0; i < 20; ++i) sim.step();
    }
    CHECK(detected);
    CHECK(lost);
    CHECK(recovered);
    CHECK(aim.validSolutions() > 80);
    CHECK(tail_error < .12);
    CHECK(sim.controlState().gimbal_yaw_rad > .08);
    CHECK(sim.controlState().gimbal_pitch_rad < -.02);
    CHECK((sim.state().pose.position - start).head<2>().norm() > .02);
    aim.stop({4000000000LL, 141, 42, core::Frame::kCamera});
    const auto terminal = YAML::LoadFile(snapshot.string());
    CHECK(terminal["solution"]["status"].as<int>() == 0);
    CHECK(terminal["prediction"]["points"].size() == 0);
    sim.stop();
    std::cout << "autoaim: detected, lost, recovered; moving chassis; final "
                 "angular error="
              << aim.angularError() << " rad\n";
    std::filesystem::remove_all(directory);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    std::filesystem::remove_all(directory);
    return 1;
  }
}
