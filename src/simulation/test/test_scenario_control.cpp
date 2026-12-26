#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>

#include "simulation/backends/gazebo_sim/scenario_control.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#endif

namespace {
  using namespace pure::simulation;

  void check(bool value, const char* message) {
    if (!value) {
      throw std::runtime_error(message);
    }
  }

  void rejects(const std::function<void()>& callback, const char* message) {
    bool threw = false;
    try {
      callback();
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw, message);
  }

  void validatesAndEvaluatesTrajectories() {
    ScenarioActorConfig moving;
    moving.motion = ScenarioMotion::kSinusoidalCrossing;
    moving.center_m = {5.0, 0.0, 0.0};
    moving.amplitude_m = 2.8;
    moving.angular_frequency_radps = 0.5;
    moving.heading_rad = 1.5707963267948966;
    ScenarioConfig config;
    config.enabled = true;
    config.actors.push_back(moving);
    validateScenarioConfig(config);

    auto patrol = moving;
    patrol.motion = ScenarioMotion::kRandomPatrol;
    for (int i = 0; i < 500; ++i) {
      const auto pose = evaluateScenarioMotion(patrol, i * 0.1);
      check((pose.position - patrol.center_m).norm() <= patrol.amplitude_m,
            "random patrol left disk");
      check(pose.velocity.norm() <= patrol.max_speed_mps, "patrol overspeed");
      check(pose.position == evaluateScenarioMotion(patrol, i * 0.1).position,
            "random patrol must replay deterministically");
    }

    ScenarioActorConfig invalid = moving;
    invalid.amplitude_m = 0.0;
    ScenarioConfig bad;
    bad.enabled = true;
    bad.actors.push_back(invalid);
    rejects([&] { validateScenarioConfig(bad); },
            "moving actor with zero amplitude accepted");
    ScenarioConfig duplicate;
    duplicate.enabled = true;
    duplicate.actors = {moving, moving};
    rejects([&] { validateScenarioConfig(duplicate); },
            "duplicate actor model accepted");

    const auto start = evaluateScenarioMotion(moving, 1.0);
    check(std::abs(start.position.x() - 5.0) < 1e-9,
          "crossing x should stay at center");
    check(std::abs(start.position.y() - 2.8 * std::sin(0.5)) < 1e-6,
          "crossing y formula mismatch");
    check(std::abs(start.velocity.y() - 2.8 * 0.5 * std::cos(0.5)) < 1e-6,
          "crossing velocity formula mismatch");

    ScenarioActorConfig circular;
    circular.motion = ScenarioMotion::kCircular;
    circular.center_m = {5.0, 0.0, 0.0};
    circular.amplitude_m = 1.0;
    circular.angular_frequency_radps = 1.0;
    const auto circle = evaluateScenarioMotion(circular, 0.3);
    check(std::abs(circle.position.x() - (5.0 + std::cos(0.3))) < 1e-9
              && std::abs(circle.position.y() - std::sin(0.3)) < 1e-9,
          "circular position mismatch");
    check(std::abs(circle.velocity.x() + std::sin(0.3)) < 1e-9
              && std::abs(circle.velocity.y() - std::cos(0.3)) < 1e-9,
          "circular velocity mismatch");
    check(std::abs(circle.yaw_rate_radps - 1.0) < 1e-9,
          "circular yaw rate mismatch");

    ScenarioActorConfig stop;
    stop.motion = ScenarioMotion::kStopAndGo;
    stop.center_m = {5.0, 0.0, 0.0};
    stop.amplitude_m = 2.0;
    stop.linear_speed_mps = 0.2;
    stop.stop_duration_s = 3.0;
    const auto moving_up = evaluateScenarioMotion(stop, 5.0);
    check(std::abs(moving_up.position.y() - (-2.0 + 1.0)) < 1e-9
              && std::abs(moving_up.velocity.y() - 0.2) < 1e-9,
          "stop-and-go travel segment mismatch");
    // 20 s 到达 +2 m，随后端点停车 3 s（20 s 到 23 s）。
    const auto stopped = evaluateScenarioMotion(stop, 21.0);
    check(std::abs(stopped.position.y() - 2.0) < 1e-9
              && std::abs(stopped.velocity.y()) < 1e-9,
          "stop-and-go endpoint stop mismatch");
    const auto returning = evaluateScenarioMotion(stop, 24.0);
    check(std::abs(returning.position.y() - 1.8) < 1e-9
              && std::abs(returning.velocity.y() + 0.2) < 1e-9,
          "stop-and-go return segment mismatch");

    ScenarioActorConfig ping;
    ping.motion = ScenarioMotion::kLinearPingPong;
    ping.center_m = {0.0, 0.0, 0.0};
    ping.amplitude_m = 1.0;
    ping.max_speed_mps = 0.5;
    const auto forward = evaluateScenarioMotion(ping, 0.5);
    check(std::abs(forward.position.x() + 0.75) < 1e-9
              && std::abs(forward.velocity.x() - 0.5) < 1e-9,
          "linear ping-pong forward segment mismatch");
    const auto backward = evaluateScenarioMotion(ping, 5.0);
    check(std::abs(backward.position.x() - 0.5) < 1e-9
              && std::abs(backward.velocity.x() + 0.5) < 1e-9,
          "linear ping-pong backward segment mismatch");
  }

#ifdef PURE_NAV_HAS_GAZEBO_SIM
  void physicallyDrivesGazeboActor() {
    ScenarioConfig config;
    config.enabled = true;
    ScenarioActorConfig actor;
    actor.model_name = "actor";
    actor.chassis_link = "chassis";
    actor.motion = ScenarioMotion::kSinusoidalCrossing;
    actor.center_m = {0.0, 0.0, 0.0};
    actor.amplitude_m = 0.2;
    actor.angular_frequency_radps = 2.0;
    actor.max_speed_mps = 1.0;
    actor.heading_rad = 1.5707963267948966;
    config.actors.push_back(actor);
    ScenarioControl control(config);
    check(control.truth().empty(), "truth should be empty before stepping");

    const std::string xml = R"(<sdf version='1.8'><world name='scenario'>
      <gravity>0 0 -9.81</gravity>
      <physics name='1ms' type='ignored'>
        <max_step_size>0.001</max_step_size>
        <real_time_factor>1</real_time_factor>
      </physics>
      <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
      <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
      <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
      <model name='ground'><static>true</static><link name='link'>
        <collision name='collision'><geometry><plane>
          <normal>0 0 1</normal><size>20 20</size>
        </plane></geometry></collision>
      </link></model>
      <model name='actor'><pose>0 0 0.05 0 0 1.5707963267948966</pose>
        <link name='chassis'>
          <inertial><mass>2.0</mass><inertia>
            <ixx>0.02</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.02</iyy><iyz>0</iyz><izz>0.02</izz>
          </inertia></inertial>
          <collision name='box'><geometry><box>
            <size>0.4 0.3 0.1</size></box></geometry>
            <surface><friction><ode>
              <mu>0.2</mu><mu2>0.2</mu2>
            </ode></friction></surface>
          </collision>
        </link>
      </model>
    </world></sdf>)";
    gz::sim::ServerConfig server_config;
    server_config.SetSdfString(xml);
    server_config.SetUpdateRate(1e9);
    gz::sim::Server server(server_config);
    auto system = std::static_pointer_cast<gz::sim::System>(
        control.systemHandle());
    check(static_cast<bool>(system), "scenario system handle is null");
    check(server.AddSystem(system).value_or(false),
          "scenario system could not be added to server");
    check(server.Run(true, 1, false), "initial scenario step failed");
    for (int i = 0; i < 500; ++i) {
      check(server.Run(true, 1, false), "scenario step failed");
    }
    const auto truth = control.truth();
    check(truth.size() == 1, "expected exactly one actor truth");
    const auto& state = truth.front();
    check(state.actor_id == 1 && state.model_name == "actor",
          "actor truth identity mismatch");
    check(state.simulation_time_s > 0.45, "simulation time not recorded");
    check(state.pose.position.y() > 0.08,
          "actor was not physically driven along trajectory");
    check(state.linear_velocity.y() > 0.05,
          "actor velocity truth not updated from physics");
    check(std::abs(state.pose.position.x()) < 0.2,
          "actor drifted laterally while targeting crossing");
    control.reset();
    check(control.truth().empty(), "reset should clear recorded truth");
  }
#endif
}  // namespace

int main() {
  try {
    validatesAndEvaluatesTrajectories();
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    physicallyDrivesGazeboActor();
#endif
    std::cout << "scenario control trajectories, validation and physics "
                 "integration passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
