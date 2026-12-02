#include "armor_pose.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>

namespace pure::autoaim::predictor {

  std::optional<ArmorPose> estimateArmorPose(
      const std::array<Eigen::Vector2d, 4>& corners,
      const Eigen::Matrix3d& intrinsics, const std::vector<double>& distortion,
      const std::array<double, 2>& size_m, double max_reprojection_error_px) {
    if (!intrinsics.allFinite() || intrinsics(0, 0) <= 0
        || intrinsics(1, 1) <= 0
        || (intrinsics.row(2) - Eigen::RowVector3d(0, 0, 1)).norm() > 1e-9
        || !std::isfinite(max_reprojection_error_px)
        || max_reprojection_error_px <= 0) {
      return std::nullopt;
    }
    for (double value : size_m) {
      if (!std::isfinite(value) || value <= 0) {
        return std::nullopt;
      }
    }
    if (!distortion.empty() && distortion.size() != 4 && distortion.size() != 5
        && distortion.size() != 8 && distortion.size() != 12
        && distortion.size() != 14) {
      return std::nullopt;
    }
    for (double value : distortion) {
      if (!std::isfinite(value)) {
        return std::nullopt;
      }
    }

    // 点序是模型契约的一部分，拒绝交叉、重复或近零面积的四边形。
    double sign = 0;
    std::vector<cv::Point2d> pixels;
    for (int i = 0; i < 4; ++i) {
      if (!corners[i].allFinite()) {
        return std::nullopt;
      }
      const Eigen::Vector2d a = corners[(i + 1) % 4] - corners[i];
      const Eigen::Vector2d b = corners[(i + 2) % 4] - corners[(i + 1) % 4];
      const double cross = a.x() * b.y() - a.y() * b.x();
      if (!std::isfinite(cross) || std::abs(cross) < 1e-4
          || (i && cross * sign <= 0)) {
        return std::nullopt;
      }
      sign = cross;
      pixels.emplace_back(corners[i].x(), corners[i].y());
    }
    // 左上->左下->右下->右上在图像向下的 y 轴下为负有向面积。
    if (sign >= 0) {
      return std::nullopt;
    }
    const double w = size_m[0] / 2, h = size_m[1] / 2;
    const std::vector<cv::Point3d> object{
        {-w, -h, 0},
        {-w,  h, 0},
        { w,  h, 0},
        { w, -h, 0}
    };
    cv::Mat camera(3, 3, CV_64F);
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        camera.at<double>(row, col) = intrinsics(row, col);
      }
    }

    try {
      const cv::Mat coefficients = distortion.empty()
                                     ? cv::Mat()
                                     : cv::Mat(distortion).clone();
      std::vector<cv::Mat> rotations, translations;
      cv::solvePnPGeneric(object, pixels, camera, coefficients, rotations,
                          translations, false, cv::SOLVEPNP_IPPE);
      std::optional<ArmorPose> best;
      double best_error = max_reprojection_error_px;
      for (std::size_t i = 0; i < rotations.size(); ++i) {
        cv::Mat rotation;
        cv::Rodrigues(rotations[i], rotation);
        Eigen::Matrix3d r;
        Eigen::Vector3d t;
        for (int row = 0; row < 3; ++row) {
          t[row] = translations[i].at<double>(row);
          for (int col = 0; col < 3; ++col) {
            r(row, col) = rotation.at<double>(row, col);
          }
        }
        if (!r.allFinite() || !t.allFinite() || t.z() <= 0
            || r.col(2).dot(t) <= 0) {
          continue;
        }
        bool positive_depth = true;
        for (const auto& point : object) {
          positive_depth =
              positive_depth
              && (r * Eigen::Vector3d(point.x, point.y, point.z) + t).z() > 0;
        }
        if (!positive_depth) {
          continue;
        }
        std::vector<cv::Point2d> projected;
        cv::projectPoints(object, rotations[i], translations[i], camera,
                          coefficients, projected);
        double error = 0;
        for (int j = 0; j < 4; ++j) {
          const auto delta = projected[j] - pixels[j];
          error += delta.dot(delta);
        }
        error = std::sqrt(error / 4);
        if (std::isfinite(error) && error <= best_error) {
          best_error = error;
          best = ArmorPose{t, Eigen::Quaterniond(r).normalized(), error};
        }
      }
      return best;
    } catch (const cv::Exception&) {
      return std::nullopt;
    }
  }

}  // namespace pure::autoaim::predictor
