#include "imu_calibration/calibrator.hpp"

#include <unistd.h>

#include <Eigen/SVD>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <system_error>

namespace imu_calibration {
  namespace {
    YAML::Node vector_yaml(const Eigen::Vector3d& value) {
      YAML::Node node(YAML::NodeType::Sequence);
      for (int i = 0; i < 3; ++i) {
        node.push_back(value[i]);
      }
      return node;
    }
    YAML::Node sensor_yaml(const Eigen::Vector3d& bias,
                           const Eigen::Vector3d& scale,
                           const Eigen::Matrix3d& covariance, double dt,
                           const char* unit, bool calibrated) {
      const Eigen::Vector3d stddev =
          covariance.diagonal().cwiseMax(0.0).cwiseSqrt();
      YAML::Node node;
      node["bias"] = vector_yaml(bias);
      node["scale"] = vector_yaml(scale);
      node["scale_calibrated"] = calibrated;
      node["noise_std"] = vector_yaml(stddev);
      for (int i = 0; i < 3; ++i) {
        node["noise_covariance"].push_back(
            vector_yaml(covariance.row(i).transpose()));
      }
      node["noise_density"] = vector_yaml(stddev * std::sqrt(dt));
      node["unit"] = unit;
      return node;
    }
  }  // namespace

  void Settings::validate() const {
    const auto node = to_yaml();
    for (const auto& entry : node) {
      const double value = entry.second.as<double>();
      if (!std::isfinite(value) || value <= 0) {
        throw std::invalid_argument(entry.first.as<std::string>()
                                    + " must be finite and positive");
      }
    }
    if (min_samples < 3) {
      throw std::invalid_argument("min_samples must be >= 3");
    }
    if (face_angle_deg >= 45) {
      throw std::invalid_argument("face_angle_deg must be < 45");
    }
    if (min_scale >= max_scale) {
      throw std::invalid_argument("min_scale must be < max_scale");
    }
  }

  YAML::Node Settings::to_yaml() const {
    YAML::Node node;
#define IMU_SETTING(name) node[#name] = name
    IMU_SETTING(gravity);
    IMU_SETTING(still_duration);
    IMU_SETTING(sample_duration);
    IMU_SETTING(min_samples);
    IMU_SETTING(max_sample_gap);
    IMU_SETTING(accel_std_threshold);
    IMU_SETTING(gyro_std_threshold);
    IMU_SETTING(gyro_norm_threshold);
    IMU_SETTING(face_angle_deg);
    IMU_SETTING(min_scale);
    IMU_SETTING(max_scale);
    IMU_SETTING(max_bias);
    IMU_SETTING(max_gravity_residual);
#undef IMU_SETTING
    return node;
  }

  Settings Settings::from_yaml(const YAML::Node& node) {
    if (!node.IsMap()) {
      throw std::invalid_argument("settings must be a YAML map");
    }
    Settings settings;
    const auto defaults = settings.to_yaml();
    for (const auto& entry : node) {
      const auto key = entry.first.as<std::string>();
      if (!defaults[key]) {
        throw std::invalid_argument("unknown setting: " + key);
      }
    }
#define IMU_READ(name)                                      \
  if (node[#name])                                          \
  settings.name = node[#name].as<decltype(settings.name)>()
    IMU_READ(gravity);
    IMU_READ(still_duration);
    IMU_READ(sample_duration);
    IMU_READ(min_samples);
    IMU_READ(max_sample_gap);
    IMU_READ(accel_std_threshold);
    IMU_READ(gyro_std_threshold);
    IMU_READ(gyro_norm_threshold);
    IMU_READ(face_angle_deg);
    IMU_READ(min_scale);
    IMU_READ(max_scale);
    IMU_READ(max_bias);
    IMU_READ(max_gravity_residual);
#undef IMU_READ
    settings.validate();
    return settings;
  }

  Calibrator::Calibrator(Settings settings) : settings_(settings) {
    settings_.validate();
  }

  void Calibrator::reset_pending() {
    window_.clear();
    window_faces_.clear();
    capture_.clear();
    active_face_.reset();
  }

  std::size_t Calibrator::completed_count() const {
    return std::count_if(faces_.begin(), faces_.end(),
                         [](const auto& rows) { return !rows.empty(); });
  }

  std::string Calibrator::remaining_faces() const {
    std::string result;
    for (std::size_t i = 0; i < kFaces.size(); ++i) {
      if (has_face(i)) {
        continue;
      }
      if (!result.empty()) {
        result += ", ";
      }
      result += kFaces[i];
    }
    return result;
  }

  std::optional<std::size_t> Calibrator::face(
      const Eigen::Vector3d& accel) const {
    const double norm = accel.norm();
    if (!(norm > 0.5 * settings_.gravity && norm < 1.5 * settings_.gravity)) {
      return {};
    }
    Eigen::Index axis;
    const double largest = accel.cwiseAbs().maxCoeff(&axis);
    if (largest / norm
        < std::cos(settings_.face_angle_deg * std::acos(-1.0) / 180.0)) {
      return {};
    }
    return static_cast<std::size_t>(2 * axis + (accel[axis] < 0));
  }

  template <typename Rows>
  bool Calibrator::stationary(const Rows& rows) const {
    if (rows.size() < 2) {
      return false;
    }
    // Welford avoids cancellation for nearly constant gravity measurements.
    Eigen::Vector3d am = Eigen::Vector3d::Zero(), wm = am, av = am, wv = am;
    double n = 0;
    for (const auto& row : rows) {
      if (row.gyro.norm() > settings_.gyro_norm_threshold) {
        return false;
      }
      ++n;
      const Eigen::Vector3d da = row.accel - am, dw = row.gyro - wm;
      am += da / n;
      wm += dw / n;
      av += da.cwiseProduct(row.accel - am);
      wv += dw.cwiseProduct(row.gyro - wm);
    }
    return av.maxCoeff() / (n - 1) <= std::pow(settings_.accel_std_threshold, 2)
        && wv.maxCoeff() / (n - 1) <= std::pow(settings_.gyro_std_threshold, 2);
  }

  std::optional<Event> Calibrator::add(double stamp,
                                       const Eigen::Vector3d& accel,
                                       const Eigen::Vector3d& gyro,
                                       const std::string& frame_id) {
    if (!std::isfinite(stamp) || stamp <= 0 || !accel.allFinite()
        || !gyro.allFinite()) {
      reset_pending();
      return Event{EventKind::invalid,
                   "无效数值或非正时间戳，已重置当前面采样"};
    }
    if (!frame_id_) {
      frame_id_ = frame_id;
    } else if (*frame_id_ != frame_id) {
      reset_pending();
      return Event{EventKind::invalid,
                   "frame_id 变化，拒绝混用坐标系，请重启标定"};
    }
    if (last_time_ && stamp <= *last_time_) {
      reset_pending();
      return Event{EventKind::invalid,
                   "时间戳重复或倒退，已重置当前面；时间回绕请重启"};
    }
    if (last_time_ && stamp - *last_time_ > settings_.max_sample_gap) {
      reset_pending();
    }
    last_time_ = stamp;
    const auto current = face(accel);
    const Sample row{stamp, accel, gyro};
    window_.push_back(row);
    window_faces_.push_back(current);
    while (window_.size() > 2
           && stamp - window_[1].stamp >= settings_.still_duration) {
      window_.pop_front();
      window_faces_.pop_front();
    }
    const bool ready = window_.size() >= 3
                    && stamp - window_.front().stamp >= settings_.still_duration
                    && stationary(window_)
                    && std::all_of(
                           window_faces_.begin(), window_faces_.end(),
                           [current](const auto& f) { return f == current; });
    if (!ready || !current || has_face(*current)) {
      const auto previous = active_face_;
      capture_.clear();
      active_face_.reset();
      if (previous) {
        return Event{EventKind::motion, std::string(kFaces[*previous])
                                            + " 面发生移动，重新等待静止"};
      }
      return {};
    }
    if (active_face_ != current) {
      active_face_ = current;
      capture_ = {row};
      return Event{EventKind::started, std::string("识别到 ") + kFaces[*current]
                                           + " 面，保持静止，开始采样"};
    }
    capture_.push_back(row);
    if (!stationary(capture_)) {
      reset_pending();
      return Event{EventKind::motion, std::string(kFaces[*current])
                                          + " 面采样波动过大，重新等待静止"};
    }
    if (stamp - capture_.front().stamp >= settings_.sample_duration
        && capture_.size() >= static_cast<std::size_t>(settings_.min_samples)) {
      faces_[*current] = std::move(capture_);
      reset_pending();
      return Event{EventKind::completed,
                   std::string("已校准 ") + kFaces[*current] + " 面 ("
                       + std::to_string(completed_count()) + "/6)"};
    }
    return {};
  }

  YAML::Node Calibrator::solve() const {
    if (completed_count() != 6) {
      throw std::runtime_error("需要完整六面数据");
    }
    Eigen::Matrix<double, 6, 3> means;
    Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < 6; ++i) {
      Eigen::Vector3d a = Eigen::Vector3d::Zero(), w = a;
      for (const auto& row : faces_[i]) {
        a += row.accel;
        w += row.gyro;
      }
      means.row(i) = (a / static_cast<double>(faces_[i].size())).transpose();
      gyro_bias += w / static_cast<double>(faces_[i].size()) / 6.0;
    }
    const Eigen::Matrix<double, 6, 3> u = means / settings_.gravity;
    Eigen::Matrix<double, 6, 6> design;
    design.leftCols<3>() = u.array().square().matrix();
    design.rightCols<3>() = u;
    const Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(
        design, Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.singularValues()[5] <= 0
        || svd.singularValues()[0] / svd.singularValues()[5] > 1e5) {
      throw std::runtime_error("六面数据退化，无法求解，请重新摆放");
    }
    const Eigen::Matrix<double, 6, 1> coeff = svd.solve(
        Eigen::Matrix<double, 6, 1>::Ones());
    const Eigen::Vector3d c = coeff.head<3>(), d = coeff.tail<3>();
    if (!coeff.allFinite() || (c.array() <= 0).any()) {
      throw std::runtime_error("拟合不是有效椭球");
    }
    const Eigen::Vector3d bias_u = -d.cwiseQuotient(2.0 * c);
    const Eigen::Vector3d scale =
        (c / (1.0 + c.dot(bias_u.cwiseProduct(bias_u)))).cwiseSqrt();
    const Eigen::Vector3d bias = bias_u * settings_.gravity;
    if (!scale.allFinite() || !bias.allFinite()
        || (scale.array() < settings_.min_scale).any()
        || (scale.array() > settings_.max_scale).any()
        || (bias.array().abs() > settings_.max_bias).any()) {
      throw std::runtime_error(
          "零偏或比例系数超出允许范围，请检查单位、话题及摆放");
    }
    Eigen::Matrix3d accel_ss = Eigen::Matrix3d::Zero(), gyro_ss = accel_ss;
    double residual_ss = 0, dt_sum = 0;
    std::size_t count = 0, dof = 0;
    std::vector<double> intervals;
    for (std::size_t i = 0; i < 6; ++i) {
      Eigen::Vector3d wm = Eigen::Vector3d::Zero();
      for (const auto& row : faces_[i]) {
        wm += row.gyro;
      }
      wm /= static_cast<double>(faces_[i].size());
      for (std::size_t j = 0; j < faces_[i].size(); ++j) {
        const auto& row = faces_[i][j];
        const Eigen::Vector3d corrected =
            (row.accel - bias).cwiseProduct(scale);
        const Eigen::Vector3d ac =
            (row.accel - means.row(i).transpose()).cwiseProduct(scale);
        const Eigen::Vector3d wc = row.gyro - wm;
        accel_ss += ac * ac.transpose();
        gyro_ss += wc * wc.transpose();
        residual_ss += std::pow(corrected.norm() - settings_.gravity, 2);
        if (j > 0) {
          const double dt = row.stamp - faces_[i][j - 1].stamp;
          intervals.push_back(dt);
          dt_sum += dt;
        }
      }
      count += faces_[i].size();
      dof += faces_[i].size() - 1;
    }
    const double residual = std::sqrt(residual_ss / static_cast<double>(count));
    if (!std::isfinite(residual) || residual > settings_.max_gravity_residual) {
      throw std::runtime_error("标定后重力模长 RMS 误差过大: "
                               + std::to_string(residual));
    }
    const double dt = dt_sum / static_cast<double>(intervals.size());
    double dt_ss = 0;
    for (const double interval : intervals) {
      dt_ss += std::pow(interval - dt, 2);
    }
    const double jitter =
        std::sqrt(dt_ss / static_cast<double>(intervals.size())) / dt;
    YAML::Node result;
    result["schema_version"] = 1;
    result["complete"] = true;
    result["frame_id"] = frame_id_.value_or("");
    result["gravity"] = settings_.gravity;
    result["correction"] = "corrected = (raw - bias) * scale";
    for (const char* axis : {"x", "y", "z"}) {
      result["axes"].push_back(axis);
    }
    result["accelerometer"] = sensor_yaml(
        bias, scale, accel_ss / static_cast<double>(dof), dt, "m/s^2", true);
    result["gyroscope"] = sensor_yaml(gyro_bias, Eigen::Vector3d::Ones(),
                                      gyro_ss / static_cast<double>(dof), dt,
                                      "rad/s", false);
    result["gyroscope_scale_note"] =
        "Unobservable from stationary six-face data; identity only. Requires a "
        "known angular-rate/angle reference.";
    result["noise_convention"] =
        "Pooled within-face sample standard deviation after correction; "
        "noise_density = noise_std * sqrt(mean_dt), two-sided PSD convention, "
        "units (m/s^2)/sqrt(Hz) and (rad/s)/sqrt(Hz). White-noise "
        "approximation, not Allan bias random walk.";
    auto quality = result["quality"];
    quality["gravity_norm_rms"] = residual;
    quality["sample_rate_hz"] = 1.0 / dt;
    quality["sample_interval_relative_std"] = jitter;
    quality["noise_density_reliable"] = jitter < 0.1;
    for (std::size_t i = 0; i < 6; ++i) {
      quality["face_sample_counts"][kFaces[i]] = faces_[i].size();
      quality["face_accel_means"][kFaces[i]] = vector_yaml(
          means.row(i).transpose());
    }
    result["parameters"] = settings_.to_yaml();
    return result;
  }

  void write_result(const std::filesystem::path& path,
                    const YAML::Node& result) {
    YAML::Emitter emitter;
    emitter.SetDoublePrecision(17);
    emitter << result;
    if (!emitter.good()) {
      throw std::runtime_error("YAML serialization failed: "
                               + emitter.GetLastError());
    }
    const std::string data = std::string(emitter.c_str()) + "\n";
    std::string temporary = (path.parent_path() / ".imu_calib_XXXXXX").string();
    std::vector<char> name(temporary.begin(), temporary.end());
    name.push_back('\0');
    int fd = ::mkstemp(name.data());
    if (fd < 0) {
      throw std::system_error(errno, std::generic_category(), "mkstemp");
    }
    try {
      std::size_t offset = 0;
      while (offset < data.size()) {
        const auto n = ::write(fd, data.data() + offset, data.size() - offset);
        if (n < 0 && errno == EINTR) {
          continue;
        }
        if (n <= 0) {
          throw std::system_error(n == 0 ? EIO : errno, std::generic_category(),
                                  "write");
        }
        offset += static_cast<std::size_t>(n);
      }
      if (::fsync(fd) != 0) {
        throw std::system_error(errno, std::generic_category(), "fsync");
      }
      const int close_result = ::close(fd);
      fd = -1;
      if (close_result != 0) {
        throw std::system_error(errno, std::generic_category(), "close");
      }
      if (::rename(name.data(), path.c_str()) != 0) {
        throw std::system_error(errno, std::generic_category(), "rename");
      }
    } catch (...) {
      if (fd >= 0) {
        ::close(fd);
      }
      ::unlink(name.data());
      throw;
    }
  }
}  // namespace imu_calibration
