#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>

#include "autoaim_snapshot.hpp"
#include "debug_snapshot.hpp"

int main() {
  const auto directory = std::filesystem::temp_directory_path()
                       / ("pure-nav-snapshot-" + std::to_string(getpid()));
  try {
    const auto path = directory / "state.json";
    pure::core::AutoAimInput input;
    input.image.width = 16;
    input.image.height = 16;
    input.image.stride_bytes = 48;
    input.image.format = pure::core::PixelFormat::kRgb8;
    input.image.pixels.assign(16 * 16 * 3, 120);
    input.image.header.sequence = 18446744073709551615ULL;
    pure::core::DetectionFrame detections;
    detections.detections.resize(300);
    detections.detections[0].confidence =
        std::numeric_limits<double>::quiet_NaN();
    pure::core::TargetPrediction prediction;
    prediction.points.resize(220);
    prediction.lidar_assisted = true;
    pure::core::DynamicObstacle obstacle;
    obstacle.header = {5, 1, 1, pure::core::Frame::kMap};
    obstacle.position = {1, 2, 3};
    obstacle.velocity = {.1, .2, .3};
    obstacle.radius_m = .2;
    obstacle.valid_until_ns = 9;
    obstacle.track_id = 3;
    obstacle.confirmed = true;
    input.lidar_obstacles.push_back(obstacle);
    pure::ui::AutoAimSimulationTruth truth;
    truth.target_position = {1, 2, 3};
    truth.target_image_point = {7, 8};
    truth.target_image_valid = true;
    truth.angular_error_rad = .01;
    truth.time_s = 2.5;
    pure::core::AimSolution solution;
    solution.flight_time_s = .25;
    solution.fire_authorized = true;
    pure::ui::writeAutoAimSnapshot(path, input, detections, prediction,
                                   solution, 1.2, 0.5, false, false, &truth);
    const auto aim = YAML::LoadFile(path.string());
    if (aim["image"]["data_url"].as<std::string>().find(
            "data:image/jpeg;base64,")
        != 0) {
      throw std::runtime_error("debug pixels missing from snapshot");
    }
    if (aim["kind"].as<std::string>() != "autoaim"
        || aim["image"]["sequence"].as<std::string>() != "18446744073709551615"
        || aim["detections"].size() != 256
        || aim["prediction"]["points"].size() != 201
        || !aim["solution"]["fire_authorized"].as<bool>()
        || std::abs(aim["solution"]["flight_time_s"].as<double>() - .25) > 1e-9
        || !aim["detections"][0]["confidence"].IsNull()
        || aim["lidar_obstacles"].size() != 1
        || std::abs(aim["lidar_obstacles"][0]["velocity"][1].as<double>() - .2)
               > 1e-9
        || !aim["prediction"]["lidar_assisted"].as<bool>()
        || std::abs(aim["oracle"]["time_s"].as<double>() - 2.5) > 1e-9
        || aim["oracle"]["target_image_point"].size() != 2) {
      throw std::runtime_error(
          "invalid autoaim snapshot bounds or numeric encoding");
    }
    pure::core::NavigationState state;
    state.header.session = 18446744073709551615ULL;
    state.pose.position.x() = std::numeric_limits<double>::quiet_NaN();
    pure::ui::writeDebugSnapshot(path, state, {}, {}, {});
    auto data = YAML::LoadFile(path.string());
    if (data["state"]["session"].as<std::string>() != "18446744073709551615"
        || !data["state"]["position"][0].IsNull()
        || data["version"].as<int>() != 1) {
      throw std::runtime_error("invalid JSON numeric encoding");
    }
    state.header.sequence = 42;
    pure::ui::writeDebugSnapshot(path, state, {}, {}, {});
    data = YAML::LoadFile(path.string());
    if (data["state"]["sequence"].as<int>() != 42
        || std::distance(std::filesystem::directory_iterator(directory),
                         std::filesystem::directory_iterator{})
               != 1) {
      throw std::runtime_error(
          "atomic replacement left wrong frame or temp files");
    }
    auto volume = std::make_shared<pure::core::GridMap3D>();
    volume->header.frame = pure::core::Frame::kMap;
    volume->width = 3;
    volume->height = 1;
    volume->depth = 1;
    volume->origin = {1, 2, 3};
    volume->resolution_m = .2;
    volume->cells = {pure::core::Occupancy::kUnknown,
                     pure::core::Occupancy::kFree,
                     pure::core::Occupancy::kOccupied};
    pure::ui::SnapshotExtras extras;
    // 模拟仿真时钟从零开始，状态滞后 250 ms。快照时间戳应保持原值。
    state.header.stamp_ns = 123;
    extras.state_steady_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count()
        - 250000000;
    pure::ui::writeDebugSnapshot(path, state, {}, {}, {}, extras);
    data = YAML::LoadFile(path.string());
    const double age_ms = data["state_age_ms"].as<double>();
    if (age_ms < 249 || age_ms > 3000
        || data["state"]["stamp_ns"].as<int>() != 123) {
      throw std::runtime_error("simulation snapshot clock mismatch");
    }
    extras.scan.header = {30, 7, 1, pure::core::Frame::kMap};
    extras.scan.points.emplace_back();
    extras.scan.points.back().position = {2, 3, 4};

    extras.occupancy = volume;
    auto surface = std::make_shared<pure::core::GridMap2D>();
    surface->header.frame = pure::core::Frame::kOdom;
    surface->width = surface->height = 1;
    surface->resolution_m = .2;
    surface->cells.resize(1);
    surface->cells[0].ground_z = .3;
    surface->cells[0].type = pure::core::TerrainType::kSlope;
    extras.surface = surface;
    extras.esdf.header.frame = pure::core::Frame::kMap;
    pure::core::LidarPoint distance;
    distance.position = {1, 2, .3};
    distance.intensity = .7;
    extras.esdf.points.push_back(distance);
    extras.frames.push_back({"camera", {}});
    extras.accepts_goals = true;
    extras.goal.task_id = 42;
    extras.goal_status = "accepted";
    extras.dynamic_obstacles.push_back(obstacle);
    extras.dynamic_source = "hybrid";
    extras.m_detector_points.header = {30, 7, 1, pure::core::Frame::kMap};
    extras.m_detector_points.points.push_back(distance);
    extras.robot_length_m = 0.65;
    extras.robot_width_m = 0.58;
    extras.robot_height_m = 0.52;
    extras.events.push_back(
        {1735230000123LL, "INFO", "planner", "global route ready (len=4.2m)"});
    pure::ui::writeDebugSnapshot(path, state, {}, {}, {}, extras);
    const auto scan_snapshot = YAML::LoadFile(path.string())["scan"];
    if (scan_snapshot["sequence"].as<unsigned>() != 7
        || scan_snapshot["points"][0][2].as<double>() != 4) {
      throw std::runtime_error(
          "registered scan is missing from the debug snapshot");
    }
    data = YAML::LoadFile(path.string());
    if (data["surface"]["frame"].as<int>() != 2
        || data["surface"]["types"][0].as<int>() != 2
        || std::abs(data["esdf"]["distances_m"][0].as<double>() - .7) > 1e-5
        || data["frames"][0]["name"].as<std::string>() != "camera") {
      throw std::runtime_error(
          "invalid surface frame or distance/frame debug layers");
    }
    if (data["occupancy"]["points"].size() != 1
        || std::abs(data["occupancy"]["points"][0][0].as<double>() - 1.5) > 1e-8
        || !data["accepts_goals"].as<bool>()
        || data["goal"]["task_id"].as<int>() != 42) {
      throw std::runtime_error("invalid occupancy or goal snapshot");
    }
    if (data["dynamic_obstacles"].size() != 1
        || data["dynamic_obstacles"][0]["id"].as<int>() != 3
        || data["dynamic_obstacles"][0]["source"].as<std::string>() != "hybrid"
        || data["m_detector_points"]["points"].size() != 1
        || std::abs(data["robot_footprint"]["length_m"].as<double>() - 0.65)
               > 1e-8
        || data["events"].size() != 1
        || data["events"][0]["component"].as<std::string>() != "planner") {
      throw std::runtime_error(
          "invalid dynamic obstacles, m_detector_points or events snapshot");
    }
    std::filesystem::remove_all(directory);
    return 0;
  } catch (const std::exception& error) {
    std::filesystem::remove_all(directory);
    std::cerr << error.what() << '\n';
    return 1;
  }
}
