// UWB-relative multi-agent separation and 3D point-cloud obstacle avoidance.
// Inputs are local relative measurements; no GPS or hardware-specific I/O is used.
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "nav_core.hpp"

namespace swarmos {
namespace safety {

struct Vec3 {
  double x = 0.0, y = 0.0, z = 0.0;
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
};

struct Obstacle {
  Vec3 center;
  double radius = 0.0;
};

inline double dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline double norm(const Vec3& v) { return std::sqrt(dot(v, v)); }

inline Vec3 limit(const Vec3& v, double maximum) {
  const double n = norm(v);
  return n > maximum && n > 0.0 ? v * (maximum / n) : v;
}

// Repels from UWB peer positions inside the 3-5 m safety band.
inline Vec3 uwb_separation(const Vec3& position, const std::vector<Vec3>& peers,
                           double preferred_spacing_m = 4.0, double correction_gain = 1.0) {
  if (preferred_spacing_m < 3.0 || preferred_spacing_m > 5.0)
    throw std::invalid_argument("preferred spacing must be between 3 and 5 metres");
  Vec3 correction{};
  for (const Vec3& peer : peers) {
    Vec3 away = position - peer;
    double distance = norm(away);
    if (distance < 1e-9) {
      away = {1.0, 0.0, 0.0};
      distance = 0.0;
    }
    if (distance < preferred_spacing_m) {
      const double scale = correction_gain * (preferred_spacing_m - distance) /
                           std::max(distance, 0.25);
      correction = correction + away * scale;
    }
  }
  return limit(correction, correction_gain * 2.0);
}

// All LiDAR/stereo returns can be supplied, including returns from any azimuth/elevation.
inline Vec3 obstacle_avoidance(const Vec3& position, const std::vector<Obstacle>& obstacles,
                               double influence_radius_m = 8.0, double gain = 1.0) {
  if (influence_radius_m <= 0.0 || gain < 0.0)
    throw std::invalid_argument("influence radius must be positive and gain non-negative");
  Vec3 force{};
  for (const Obstacle& obstacle : obstacles) {
    Vec3 away = position - obstacle.center;
    const double center_distance = norm(away);
    if (center_distance < 1e-9) away = {1.0, 0.0, 0.0};
    const double clearance = center_distance - std::max(0.0, obstacle.radius);
    if (clearance >= influence_radius_m) continue;
    const double safe_clearance = std::max(clearance, 0.25);
    const double strength = gain * (1.0 / safe_clearance - 1.0 / influence_radius_m) /
                            (safe_clearance * safe_clearance);
    force = force + away * (strength / std::max(center_distance, 1.0));
  }
  return limit(force, gain * 4.0);
}

inline Vec3 safety_velocity(const Vec3& position, const Vec3& preferred_velocity,
                            const std::vector<Vec3>& uwb_peers,
                            const std::vector<Obstacle>& point_cloud,
                            double max_speed) {
  if (max_speed <= 0.0) throw std::invalid_argument("max_speed must be positive");
  const Vec3 separation = uwb_separation(position, uwb_peers);
  const Vec3 obstacle = obstacle_avoidance(position, point_cloud);
  return limit(preferred_velocity + separation + obstacle, max_speed);
}

}  // namespace safety
}  // namespace swarmos
