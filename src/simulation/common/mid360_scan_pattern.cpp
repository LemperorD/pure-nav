#include "mid360_scan_pattern.hpp"

#include <algorithm>
#include <cmath>

namespace pure::simulation {
  namespace {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;

    double wrapTwoPi(double angle_rad) {
      double wrapped = std::fmod(angle_rad, kTwoPi);
      if (wrapped < 0.0) {
        wrapped += kTwoPi;
      }
      return wrapped;
    }
  }  // namespace

  Mid360Ray sampleMid360Ray(double frame_start_s, std::size_t index,
                            const Mid360ScanConfig& config) {
    const std::size_t total = std::max<std::size_t>(1,
                                                    config.samples_per_frame);
    const double duration = config.frame_duration_s > 0.0
                              ? config.frame_duration_s
                              : 0.1;
    const double fraction = static_cast<double>(index)
                          / static_cast<double>(total);
    const double offset_s = fraction * duration;
    // Use continuous global simulation time so consecutive scans advance the
    // dual-prism phase instead of repeating fixed mechanical rings.
    const double t = (std::isfinite(frame_start_s) ? frame_start_s : 0.0)
                   + offset_s;

    const double prism_phase = kTwoPi * config.prism_freq_hz * t;
    const double azimuth = wrapTwoPi(kTwoPi * config.azimuth_freq_hz * t
                                     + config.azimuth_mod_rad
                                           * std::sin(prism_phase));

    const double elev_mid =
        0.5 * (config.min_elevation_rad + config.max_elevation_rad);
    const double elev_half =
        0.5 * (config.max_elevation_rad - config.min_elevation_rad);
    const double elevation = elev_mid
                           + elev_half
                                 * std::sin(kTwoPi * config.elevation_freq_hz
                                                * t
                                            + config.elevation_phase_mod_rad
                                                  * std::sin(prism_phase));

    Mid360Ray ray;
    ray.azimuth_rad = azimuth;
    ray.elevation_rad = std::clamp(elevation, config.min_elevation_rad,
                                   config.max_elevation_rad);
    ray.offset_ns = static_cast<std::uint32_t>(std::llround(offset_s * 1e9));
    return ray;
  }

  core::Vec3d mid360RayDirection(const Mid360Ray& ray) noexcept {
    const double cos_el = std::cos(ray.elevation_rad);
    return {cos_el * std::cos(ray.azimuth_rad),
            cos_el * std::sin(ray.azimuth_rad), std::sin(ray.elevation_rad)};
  }
}  // namespace pure::simulation
