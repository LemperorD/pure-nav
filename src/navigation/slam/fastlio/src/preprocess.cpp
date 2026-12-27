#include "preprocess.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fastlio {
  namespace {
    // 与原版 give_feature 相同，所有角度门限先转成余弦再作比较。
    const double jump_up_limit = std::cos(deg2rad(170.0));
    const double jump_down_limit = std::cos(deg2rad(8.0));
    const double cos160 = std::cos(deg2rad(160.0));
    const double smallp_intersect = std::cos(deg2rad(172.5));
    constexpr double smallp_ratio = 1.2;
    constexpr double inf_bound = 10;
    constexpr std::size_t group_size = 8;

    double milliseconds(TIME_UNIT unit) {
      switch (unit) {
        case SEC:
          return 1000;
        case MS:
          return 1;
        case US:
          return 1e-3;
        case NS:
          return 1e-6;
      }
      throw std::invalid_argument("未知逐点时间单位");
    }
  }  // namespace

  PointCloudXYZI::Ptr Preprocess::process(const std::vector<RawPoint>& points) {
    if (N_SCANS < 1 || N_SCANS > 128 || point_filter_num <= 0
        || !std::isfinite(blind) || blind < 0 || !std::isfinite(SCAN_RATE)
        || SCAN_RATE <= 0) {
      throw std::invalid_argument("扫描线数、抽稀步长、盲区或扫描频率无效");
    }
    corners.clear();
    PointCloudXYZI::Ptr result(new PointCloudXYZI);
    result->reserve(points.size());
    std::vector<PointCloudXYZI> lines(N_SCANS);
    const double scale = milliseconds(lidar_type == AVIA ? NS : time_unit);
    // 有逐点时间时优先使用传感器时间。只有整帧缺少时间才用各线的方位角估计。
    const bool estimate =
        lidar_type == VELO16
        && std::none_of(points.begin(), points.end(), [](const RawPoint& p) {
             return p.offset > 0 && std::isfinite(p.offset);
           });
    std::vector<double> first_angle(N_SCANS);
    std::vector<double> last_ms(N_SCANS, -1);
    std::size_t valid = 0;
    for (const auto& raw : points) {
      if (raw.ring >= N_SCANS
          || (lidar_type == AVIA && (raw.tag & 0x30) > 0x10)) {
        continue;
      }
      PointType point{};
      point.x = raw.x;
      point.y = raw.y;
      point.z = raw.z;
      point.intensity = raw.intensity;
      if (!point.getVector3fMap().allFinite() || !std::isfinite(point.intensity)
          || point.getVector3fMap().squaredNorm() <= blind * blind) {
        continue;
      }
      double offset_ms = lidar_type == MARSIM ? 0 : raw.offset * scale;
      if (estimate) {
        const double angle = std::atan2(raw.y, raw.x);
        const auto line = raw.ring;
        if (last_ms[line] < 0) {
          first_angle[line] = angle;
        }
        const double period = 1000.0 / SCAN_RATE;
        offset_ms = std::fmod(first_angle[line] - angle + 2 * M_PI, 2 * M_PI)
                  * period / (2 * M_PI);
        if (offset_ms < last_ms[line]) {
          offset_ms += period;
        }
        last_ms[line] = offset_ms;
      }
      if (!std::isfinite(offset_ms) || offset_ms < 0
          || offset_ms > std::numeric_limits<float>::max()) {
        continue;
      }
      point.curvature = static_cast<float>(offset_ms);
      if (feature_enabled && lidar_type != MARSIM) {
        lines[raw.ring].push_back(point);
      } else if (valid++ % point_filter_num == 0) {
        result->push_back(point);
      }
    }
    for (const auto& line : lines) {
      if (!line.empty()) {
        give_feature(line, *result);
      }
    }
    return result;
  }

  void Preprocess::give_feature(const PointCloudXYZI& pl,
                                PointCloudXYZI& surfaces) {
    const auto plsize = pl.size();
    std::vector<orgtype> types(plsize);
    for (std::size_t i = 0; i < plsize; ++i) {
      types[i].range = std::hypot(pl[i].x, pl[i].y);
      if (i + 1 < plsize) {
        types[i].dista = calc_dist(pl[i], pl[i + 1]);
      }
    }
    std::size_t head = 0;
    while (head < plsize && types[head].range < blind) {
      ++head;
    }
    // 在同一扫描线上，局部平面的交线近似直线。相邻两段方向突变时标记交界。
    V3D curr_direct = V3D::Zero();
    V3D last_direct = V3D::Zero();
    bool last_plane = false;
    for (std::size_t i = head; i + group_size < plsize; ++i) {
      if (types[i].range < blind) {
        continue;
      }
      std::size_t end = i;
      const int kind = plane_judge(pl, types, i, end, curr_direct);
      if (kind == 1) {
        for (std::size_t j = i; j <= end; ++j) {
          types[j].ftype = (j == i || j == end) ? Poss_Plane : Real_Plane;
        }
        if (last_plane) {
          types[i].ftype = std::abs(last_direct.dot(curr_direct)) < 0.707
                             ? Edge_Plane
                             : Real_Plane;
        }
        last_direct = curr_direct;
        i = end - 1;
      } else {
        i = end;
      }
      last_plane = kind == 1;
    }

    // 检查左右邻点与激光射线的夹角，用间距突变识别遮挡边缘。
    auto plsize2 = plsize > 3 ? plsize - 3 : 0;
    for (std::size_t i = head + 3; i < plsize2; i++) {
      if (types[i].range < blind || types[i].ftype >= Real_Plane) {
        continue;
      }

      if (types[i - 1].dista < 1e-16 || types[i].dista < 1e-16) {
        continue;
      }

      Eigen::Vector3d vec_a(pl[i].x, pl[i].y, pl[i].z);
      Eigen::Vector3d vecs[2];

      for (int j = 0; j < 2; j++) {
        std::size_t neighbor = i - 1;
        if (j == 1) {
          neighbor = i + 1;
        }

        if (types[neighbor].range < blind) {
          if (types[i].range > inf_bound) {
            types[i].edj[j] = Nr_inf;
          } else {
            types[i].edj[j] = Nr_blind;
          }
          continue;
        }

        vecs[j] = Eigen::Vector3d(pl[neighbor].x, pl[neighbor].y,
                                  pl[neighbor].z);
        vecs[j] = vecs[j] - vec_a;

        types[i].angle[j] = vec_a.dot(vecs[j]) / vec_a.norm() / vecs[j].norm();
        if (types[i].angle[j] < jump_up_limit) {
          types[i].edj[j] = Nr_180;
        } else if (types[i].angle[j] > jump_down_limit) {
          types[i].edj[j] = Nr_zero;
        }
      }

      if (types[i].edj[Prev] < Nr_inf && types[i].edj[Next] < Nr_inf) {
        types[i].intersect = vecs[Prev].normalized().dot(
            vecs[Next].normalized());
      }
      if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_zero
          && types[i].dista > 0.0225
          && types[i].dista > 4 * types[i - 1].dista) {
        if (types[i].intersect > cos160) {
          if (edge_jump_judge(types, i, Prev)) {
            types[i].ftype = Edge_Jump;
          }
        }
      } else if (types[i].edj[Prev] == Nr_zero && types[i].edj[Next] == Nr_nor
                 && types[i - 1].dista > 0.0225
                 && types[i - 1].dista > 4 * types[i].dista) {
        if (types[i].intersect > cos160) {
          if (edge_jump_judge(types, i, Next)) {
            types[i].ftype = Edge_Jump;
          }
        }
      } else if (types[i].edj[Prev] == Nr_nor && types[i].edj[Next] == Nr_inf) {
        if (edge_jump_judge(types, i, Prev)) {
          types[i].ftype = Edge_Jump;
        }
      } else if (types[i].edj[Prev] == Nr_inf && types[i].edj[Next] == Nr_nor) {
        if (edge_jump_judge(types, i, Next)) {
          types[i].ftype = Edge_Jump;
        }

      } else if (types[i].edj[Prev] > Nr_nor && types[i].edj[Next] > Nr_nor) {
        if (types[i].ftype == Nor) {
          types[i].ftype = Wire;
        }
      }
    }

    // 短线段若两侧距离接近且近似共线，可补为面点。
    plsize2 = plsize - 1;
    double ratio;
    for (std::size_t i = head + 1; i < plsize2; i++) {
      if (types[i].range < blind || types[i - 1].range < blind
          || types[i + 1].range < blind) {
        continue;
      }

      if (types[i - 1].dista < 1e-8 || types[i].dista < 1e-8) {
        continue;
      }

      if (types[i].ftype == Nor) {
        if (types[i - 1].dista > types[i].dista) {
          ratio = types[i - 1].dista / types[i].dista;
        } else {
          ratio = types[i].dista / types[i - 1].dista;
        }

        if (types[i].intersect < smallp_intersect && ratio < smallp_ratio) {
          if (types[i - 1].ftype == Nor) {
            types[i - 1].ftype = Real_Plane;
          }
          if (types[i + 1].ftype == Nor) {
            types[i + 1].ftype = Real_Plane;
          }
          types[i].ftype = Real_Plane;
        }
      }
    }

    // 对连续面点按步长抽样，尾部不满一组时输出质心并保留平均采样时间。
    std::size_t i = head;
    while (i < plsize) {
      if (types[i].ftype == Edge_Jump || types[i].ftype == Edge_Plane) {
        corners.push_back(pl[i]);
      }
      if (types[i].ftype != Poss_Plane && types[i].ftype != Real_Plane) {
        ++i;
        continue;
      }
      const auto first = i;
      PointType sum{};
      while (
          i < plsize && i - first < std::size_t(point_filter_num)
          && (types[i].ftype == Poss_Plane || types[i].ftype == Real_Plane)) {
        sum.getVector3fMap() += pl[i].getVector3fMap();
        sum.intensity += pl[i].intensity;
        sum.curvature += pl[i].curvature;
        ++i;
      }
      const auto count = i - first;
      if (count == std::size_t(point_filter_num)) {
        surfaces.push_back(pl[i - 1]);
      } else {
        sum.getVector3fMap() /= float(count);
        sum.intensity /= float(count);
        sum.curvature /= float(count);
        surfaces.push_back(sum);
      }
    }
  }

  int Preprocess::plane_judge(const PointCloudXYZI& pl,
                              const std::vector<orgtype>& types,
                              std::size_t start, std::size_t& end,
                              V3D& direction) const {
    // 参考版把两次赋值都写到了 disA。这里显式区分距离比例和固定截距（米）。
    const double target = 0.01 * types[start].range + 0.1;
    std::vector<double> gaps;
    const V3D origin = pl[start].getVector3fMap().cast<double>();
    for (end = start; end < pl.size(); ++end) {
      if (types[end].range < blind) {
        return 2;
      }
      direction = pl[end].getVector3fMap().cast<double>() - origin;
      if (end - start >= group_size
          && direction.squaredNorm() >= target * target) {
        break;
      }
      gaps.push_back(types[end].dista);
    }
    if (end == pl.size()) {
      return 0;
    }
    // 叉积模长等于底乘高，比较长度四次方与最大叉积平方，省去开方。
    double width = 0;
    for (auto j = start + 1; j < end; ++j) {
      const V3D offset = pl[j].getVector3fMap().cast<double>() - origin;
      width = std::max(width, offset.cross(direction).squaredNorm());
    }
    const double length2 = direction.squaredNorm();
    if (length2 * length2 < 225 * width) {
      return 0;
    }
    std::sort(gaps.begin(), gaps.end(), std::greater<double>());
    const double low = gaps[gaps.size() - 2];
    const double median = gaps[gaps.size() / 2];
    if (low < 1e-16) {
      return 0;
    }
    const bool uneven = lidar_type == AVIA ? gaps.front() / median >= 6.25
                                                 || median / low >= 6.25
                                           : gaps.front() / low >= 3.24;
    if (uneven) {
      return 0;
    }
    direction.normalize();
    return 1;
  }

  bool Preprocess::edge_jump_judge(const std::vector<orgtype>& types,
                                   std::size_t i, Surround side) const {
    const auto near = side == Prev ? i - 1 : i + 1;
    const auto far = side == Prev ? i - 2 : i + 2;
    if (types[near].range < blind || types[far].range < blind) {
      return false;
    }
    const double d1 = std::sqrt(types[std::min(i, near)].dista);
    const double d2 = std::sqrt(types[std::min(near, far)].dista);
    return std::max(d1, d2) <= 2 * std::min(d1, d2) && std::abs(d1 - d2) <= 0.1;
  }
}  // namespace fastlio
