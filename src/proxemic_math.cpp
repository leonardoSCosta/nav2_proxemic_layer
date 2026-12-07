#include "nav2_proxemic_layer/proxemic_math.hpp"

#include <algorithm>
#include <cmath>

namespace nav2_proxemic_layer
{

DominantSide ProxemicZoneEvaluator::parseDominantSide(
  const std::string & str,
  DominantSide fallback) noexcept
{
  if (str == "right" || str == "RIGHT") {
    return DominantSide::kRight;
  }
  if (str == "left" || str == "LEFT") {
    return DominantSide::kLeft;
  }
  if (str == "none" || str == "NONE") {
    return DominantSide::kNone;
  }
  return fallback;
}

double ProxemicZoneEvaluator::computePersonInfluenceRadius(
  const ProxemicPersonState & person) const noexcept
{
  const double amp = std::clamp(config_.amplitude, 1.0, 255.0);
  const double cutoff = std::clamp(config_.cutoff_cost, 0.5, amp - 0.1);
  const double base_var = std::max(1e-3, config_.sigma_x_sq * std::max(0.05, config_.context_scale_factor));

  const double speed = person.velocity.allFinite() ? person.velocity.norm() : 0.0;
  double max_var = base_var * std::max(1.0, config_.front_elongation_ratio);
  if (config_.enable_velocity_scaling && speed >= config_.stationary_vel_threshold) {
    max_var *= (1.0 + std::max(0.0, config_.velocity_elongation_gain) * std::min(speed, 3.0));
  }

  double gauss_r = std::sqrt(std::max(0.0, -2.0 * max_var * std::log(cutoff / amp))) +
                   std::abs(config_.dominant_side_offset_m);
  gauss_r = std::max(gauss_r, config_.intimate_radius_m);

  if (config_.enable_ips && speed >= config_.stationary_vel_threshold && !person.is_stationary) {
    double ips_len = config_.ips_max_length_m;
    if (config_.ips_scale_length_by_velocity) {
      ips_len = std::min(config_.ips_max_length_m, std::max(0.8, speed * config_.ips_time_horizon_s));
    }
    gauss_r = std::max(gauss_r, std::hypot(ips_len, 0.5 * config_.ips_width_m));
  }

  return std::min(gauss_r + 0.10, 8.0);
}

double ProxemicZoneEvaluator::evaluateDualGaussianPhi(
  const Eigen::Vector2d & q_world,
  const ProxemicPersonState & person) const noexcept
{
  if (!q_world.allFinite() || !person.position.allFinite()) {
    return 0.0;
  }

  const double var_x =
    std::max(1e-3, config_.sigma_x_sq * std::max(0.05, config_.context_scale_factor));
  const double speed = person.velocity.allFinite() ? person.velocity.norm() : 0.0;
  const bool moving = (!person.is_stationary) && (speed >= config_.stationary_vel_threshold);

  // If stationary and orientation was never observed, fall back to isotropic rear/personal Gaussian
  if (!moving && !person.has_orientation) {
    const double d2 = (q_world - person.position).squaredNorm();
    return std::exp(-0.5 * d2 / var_x);
  }

  const double yaw = std::isfinite(person.yaw)
                       ? person.yaw
                       : (moving ? std::atan2(person.velocity.y(), person.velocity.x()) : 0.0);

  // Person local axes: e_front along heading (+y_local in Fig. 23 / Eq. 3.1), e_right orthogonal right (+x_local)
  const Eigen::Vector2d e_front(std::cos(yaw), std::sin(yaw));
  const Eigen::Vector2d e_right(std::sin(yaw), -std::cos(yaw));

  // Variation (a): shift effective Gaussian center orthogonal to heading in the direction
  // OPPOSITE to the dominant side so personal space is tighter on the dominant side (Fig. 23)
  Eigen::Vector2d p_shifted = person.position;
  const double lat_off = std::max(0.0, config_.dominant_side_offset_m);
  if (lat_off > 1e-6) {
    if (person.dominant_side == DominantSide::kRight) {
      p_shifted -= lat_off * e_right;  // Shift toward left (-e_right)
    } else if (person.dominant_side == DominantSide::kLeft) {
      p_shifted += lat_off * e_right;  // Shift toward right (+e_right)
    }
  }

  const Eigen::Vector2d rel = q_world - p_shifted;
  const double x_local = rel.dot(e_right);
  const double y_local = rel.dot(e_front);

  double elongated_var_y = var_x * std::max(1.0, config_.front_elongation_ratio);
  if (moving && config_.enable_velocity_scaling) {
    elongated_var_y *=
      (1.0 + std::max(0.0, config_.velocity_elongation_gain) * std::min(speed, 3.0));
  }
  const double short_var_y = var_x;

  // Continuous indicator delta(y_local) with split at y_local = 0 (C^1 continuous seam!)
  // Variation (b): when stationary and invert_when_stationary is true, delta is inverted
  // so the rear half-plane (y_local < 0) receives elongated_var_y!
  const bool in_front_half = (y_local >= 0.0);
  const bool use_elongated =
    moving ? in_front_half : (config_.invert_when_stationary ? (!in_front_half) : in_front_half);

  const double var_y = use_elongated ? elongated_var_y : short_var_y;
  const double exponent =
    -0.5 * ((x_local * x_local) / var_x + (y_local * y_local) / std::max(1e-4, var_y));
  if (exponent < -30.0) {
    return 0.0;
  }
  return std::clamp(std::exp(exponent), 0.0, 1.0);
}

unsigned char ProxemicZoneEvaluator::evaluatePersonCost(
  const Eigen::Vector2d & q_world,
  const ProxemicPersonState & person) const noexcept
{
  if (!q_world.allFinite() || !person.position.allFinite()) {
    return 0;
  }

  double cost = 0.0;

  // 1. Intimate zone hard floor around true physical center
  const double true_dist = (q_world - person.position).norm();
  if (true_dist <= config_.intimate_radius_m) {
    cost = static_cast<double>(config_.intimate_zone_cost);
  }

  // 2. Dual-Gaussian Personal/Social Zone (Eq. 3.1 - 3.2)
  const double phi = evaluateDualGaussianPhi(q_world, person);
  const double amp = std::clamp(config_.amplitude, 1.0, 255.0);
  const double gauss_cost = amp * phi;
  if (gauss_cost >= config_.cutoff_cost) {
    cost = std::max(cost, gauss_cost);
  }

  // 3. Information Processing Space - IPS (Fig. 24, p. 58)
  const double speed = person.velocity.allFinite() ? person.velocity.norm() : 0.0;
  const bool moving = (!person.is_stationary) && (speed >= config_.stationary_vel_threshold);
  if (config_.enable_ips && moving) {
    const double yaw = std::isfinite(person.yaw)
                         ? person.yaw
                         : std::atan2(person.velocity.y(), person.velocity.x());
    const Eigen::Vector2d e_front(std::cos(yaw), std::sin(yaw));
    const Eigen::Vector2d e_right(std::sin(yaw), -std::cos(yaw));
    const Eigen::Vector2d rel0 = q_world - person.position;
    const double y0 = rel0.dot(e_front);
    const double abs_x0 = std::abs(rel0.dot(e_right));

    double ips_len = config_.ips_max_length_m;
    if (config_.ips_scale_length_by_velocity) {
      ips_len = std::min(config_.ips_max_length_m, std::max(0.8, speed * config_.ips_time_horizon_s));
    }

    if (y0 > 0.0 && y0 <= ips_len) {
      const double tan_half = std::tan(std::clamp(config_.ips_half_angle_rad, 0.1, 1.4));
      const double half_w_at_y = std::min(0.5 * config_.ips_width_m, y0 * tan_half);
      if (abs_x0 <= half_w_at_y) {
        // Gentle longitudinal decay from ips_peak_cost down to cutoff_cost at ips_len
        const double ratio = 1.0 - (y0 / std::max(0.1, ips_len));
        const double ips_c =
          config_.cutoff_cost +
          (static_cast<double>(config_.ips_peak_cost) - config_.cutoff_cost) * ratio;
        cost = std::max(cost, ips_c);
      }
    }
  }

  if (cost < config_.cutoff_cost) {
    return 0;
  }
  return static_cast<unsigned char>(std::clamp(std::llround(cost), 0LL, 254LL));
}

unsigned char ProxemicZoneEvaluator::evaluateGroupCost(
  const Eigen::Vector2d & q_world,
  const CollectiveGroupZone & group) const noexcept
{
  if (!config_.enable_collective_zones || !q_world.allFinite() ||
      !group.o_space_center.allFinite())
  {
    return 0;
  }

  const double r_o = std::max(0.15, group.o_space_radius);
  const double r_p = std::max(r_o + 0.15, group.p_space_radius);
  const double d = (q_world - group.o_space_center).norm();

  if (d > r_p * 1.35) {
    return 0;
  }

  if (d <= r_o) {
    return std::min<unsigned char>(config_.o_space_cost, 254);
  }

  // Smooth Gaussian decay across p-Space ring [r_o .. r_p]
  const double ring_span = std::max(0.10, r_p - r_o);
  const double sigma_ring = 0.55 * ring_span;
  const double u = d - r_o;
  const double c = static_cast<double>(config_.p_space_peak_cost) *
                   std::exp(-0.5 * (u * u) / (sigma_ring * sigma_ring));
  if (c < config_.cutoff_cost) {
    return 0;
  }
  return static_cast<unsigned char>(std::clamp(std::llround(c), 0LL, 254LL));
}

}  // namespace nav2_proxemic_layer

