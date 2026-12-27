#include <cmath>
#include <iostream>
#include <stdexcept>

#include "laserMapping.hpp"
#include "preprocess.h"

namespace {
  using namespace fastlio;

  void check(bool ok, const char* message) {
    if (!ok) {
      throw std::runtime_error(message);
    }
  }

  FastLioImu::ConstPtr sample(double t, double rate = 0) {
#ifdef FASTLIO_USE_ROS1
    FastLioImu::Ptr imu(new FastLioImu);
    imu->header.stamp.fromSec(t);
    imu->linear_acceleration.z = 9.809;
    imu->angular_velocity.z = rate;
#else
    auto imu = std::make_shared<FastLioImu>();
    imu->timestamp_sec = t;
    imu->linear_acceleration.z() = 9.809;
    imu->angular_velocity.z() = rate;
#endif
    return imu;
  }

  PointCloudXYZI::Ptr plane(float height, float x_offset = 0) {
    std::vector<RawPoint> points;
    for (int i = -5; i <= 5; ++i) {
      for (int j = -5; j <= 5; ++j) {
        points.push_back(
            {x_offset + i * 0.2f, j * 0.2f, height, 1, (i + 5) * 1e7});
      }
    }
    return Preprocess{}.process(points);
  }

  void initialize(LaserMapping& mapping, Synchronizer& queue) {
    MeasureGroup packet;
    queue.pushScan(0, plane(2));
    for (int i = 0; i < 10; ++i) {
      queue.pushImu(sample(i / 100.0));
    }
    check(!queue.sync_packages(packet), "缺少帧末样本时提前出队");
    queue.pushImu(sample(0.1));
    check(queue.sync_packages(packet)
              && mapping.process(packet) == FrameStatus::Initializing,
          "静止初始化失败");
  }

  void checkRotation() {
    LaserMapping mapping;
    Synchronizer queue;
    mapping.imu().set_extrinsic(V3D(0.3, 0, 0));
    initialize(mapping, queue);
    // 静止世界点在 (1,0,0)，扣除雷达相对 IMU 的 0.3 米杆臂。
    std::vector<RawPoint> points;
    for (double t : {0.1, 0.05, 0.0}) {
      points.push_back(
          {float(std::cos(t) - 0.3), float(-std::sin(t)), 0, 1, t * 1e9});
    }
    queue.pushScan(0.1, Preprocess{}.process(points), 0.2);
    // 区间两端角速度为 0 和 2，程序用中点值 1 rad/s 近似整段。
    queue.pushImu(sample(0.2, 2));
    MeasureGroup packet;
    check(queue.sync_packages(packet)
              && mapping.process(packet) == FrameStatus::Predicted,
          "少量点应只预测");
    const V3D expected(std::cos(0.1) - 0.3, -std::sin(0.1), 0);
    double error = 0;
    check(mapping.cloud().size() == 3, "漏掉帧首或帧末点");
    for (const auto& point : mapping.cloud()) {
      error = std::max(
          error, (point.getVector3fMap().cast<double>() - expected).norm());
    }
    std::cout << "旋转补偿最大误差（米） " << error << std::endl;
    check(error < 1e-5, "帧末坐标不一致");
  }

  void checkMapping() {
    MappingConfig cfg;
    cfg.scan_leaf = 0.07;
    cfg.map_leaf = 0.1;
    cfg.estimate_extrinsics = false;
    LaserMapping mapping(cfg);
    Synchronizer queue;
    initialize(mapping, queue);
    MeasureGroup packet;
    queue.pushScan(0.1, plane(2), 0.2);
    queue.pushImu(sample(0.21));
    check(queue.sync_packages(packet)
              && mapping.process(packet) == FrameStatus::MapBuilt,
          "首次建图失败");
    queue.pushScan(0.2, plane(2.04), 0.3);
    queue.pushImu(sample(0.3));
    check(queue.sync_packages(packet) && packet.imu.size() == 2
              && imuTime(*packet.imu.front()) == 0.21,
          "跨帧插值样本丢失");
    check(mapping.process(packet) == FrameStatus::Updated, "点面更新失败");
    const auto z = mapping.filter().get_x().pos.z();
    std::cout << "有效点数 " << mapping.matches() << "，修正后高度（米） " << z
              << std::endl;
    check(mapping.matches() > 0 && std::abs(z + 0.04) < 0.001,
          "高度修正方向或幅度有误");
    queue.pushScan(0.3, plane(2, 20), 0.4);
    queue.pushImu(sample(0.4));
    check(queue.sync_packages(packet)
              && mapping.process(packet) == FrameStatus::Predicted
              && mapping.matches() == 0,
          "无重叠时不应更新");
  }
}  // namespace

int main() {
  fastlio::Preprocess decoder;
  auto cloud = decoder.process(std::vector<fastlio::RawPoint>{
      {1, 0, 0, 1, 5e7},
      {0, 0, 0},
      {2, 0, 0, 1, 0, 0, 0x20}
  });
  check(cloud->size() == 1 && cloud->front().curvature == 50,
        "盲区、回波或纳秒换算错误");
  decoder.feature_enabled = true;
  std::vector<fastlio::RawPoint> line;
  for (int i = 0; i < 80; ++i) {
    line.push_back({0.05f * i, 2, 0});
  }
  check(!decoder.process(line)->empty(), "扫描线未提取到面点");
  decoder.feature_enabled = false;
  decoder.lidar_type = fastlio::OUST64;
  decoder.time_unit = fastlio::US;
  const std::vector<fastlio::RawPoint> timed{
      {1, 0, 0, 1, 50000}
  };
  check(decoder.process(timed)->front().curvature == 50, "微秒换算错误");
  decoder.lidar_type = fastlio::MARSIM;
  check(decoder.process(timed)->front().curvature == 0, "仿真瞬时帧时间错误");
  decoder.lidar_type = fastlio::VELO16;
  const std::vector<fastlio::RawPoint> quarter{
      {1,  0, 0},
      {0, -1, 0}
  };
  check(decoder.process(quarter)->back().curvature == 25,
        "十赫兹四分之一圈应为 25 毫秒");
  checkRotation();
  checkMapping();
}
