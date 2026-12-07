#ifndef NAV2_PROXEMIC_LAYER__PROXEMIC_MATH_HPP_
#define NAV2_PROXEMIC_LAYER__PROXEMIC_MATH_HPP_

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace nav2_proxemic_layer
{

enum class DominantSide
{
  kRight = 0,
  kLeft = 1,
  kNone = 2
};

struct ProxemicPersonState
{
  std::string id;
  Eigen::Vector2d position = Eigen::Vector2d::Zero();  // In costmap global frame
  Eigen::Vector2d velocity = Eigen::Vector2d::Zero();  // In costmap global frame
  double yaw = 0.0;                                    // Heading in costmap global frame
  bool has_orientation = true;
  bool is_stationary = false;
  DominantSide dominant_side = DominantSide::kRight;
};

struct CollectiveGroupZone
{
  std::string group_id;
  Eigen::Vector2d o_space_center = Eigen::Vector2d::Zero();
  double o_space_radius = 0.60;
  double p_space_radius = 1.20;
};

struct ProxemicModelConfig
{
  // Peak amplitude & cutoff on Nav2 [0..252] non-lethal cost scale
  double amplitude = 255.0;
  double cutoff_cost = 5.0;

  // Dual-Gaussian Personal Zone (docs/proxemics.pdf Eq. 3.1 & 3.2: sigma_x^2 = 0.46 / 2 = 0.23 m^2)
  double sigma_x_sq = 0.23;
  double context_scale_factor = 1.0;        // Cultural / robot-appearance / task multiplier on sigma_x^2
  double front_elongation_ratio = 4.0;      // Sigma^F_yy = 4 * sigma_x^2 (Eq. 3.2)
  bool enable_velocity_scaling = true;
  double velocity_elongation_gain = 0.50;   // Scales frontal variance by (1 + gain * speed) when walking
  double stationary_vel_threshold = 0.12;   // m/s

  // Variation (a): Dominant-side orthogonal center shift opposite to dominant side
  DominantSide default_dominant_side = DominantSide::kRight;
  double dominant_side_offset_m = 0.08;

  // Variation (b): Standing inversion of delta(y_q) (elongating rear zone when stationary)
  bool invert_when_stationary = true;

  // Intimate zone hard floor (R <= 0.45 m, or 0.20 m during HRI task)
  double intimate_radius_m = 0.45;
  unsigned char intimate_zone_cost = 252;

  // Information Processing Space - IPS (docs/proxemics.pdf Fig. 24: 45 deg spread, 1.0m width, up to 4.5m length)
  bool enable_ips = false;
  double ips_half_angle_rad = 0.785398163;  // 45 deg
  double ips_width_m = 1.00;
  double ips_max_length_m = 4.50;
  bool ips_scale_length_by_velocity = false;
  double ips_time_horizon_s = 3.5;
  unsigned char ips_peak_cost = 220;

  // Collective Zones: O-Space & p-Space (docs/proxemics.pdf Sec. 3.4.1.2)
  bool enable_collective_zones = true;
  unsigned char o_space_cost = 248;
  unsigned char p_space_peak_cost = 180;
};

/**
 * @brief Pure mathematical evaluator for individual and collective proxemic cost fields.
 */
class ProxemicZoneEvaluator
{
public:
  explicit ProxemicZoneEvaluator(const ProxemicModelConfig & config = ProxemicModelConfig{})
  : config_(config) {}

  void setConfig(const ProxemicModelConfig & config) noexcept { config_ = config; }
  const ProxemicModelConfig & getConfig() const noexcept { return config_; }

  static DominantSide parseDominantSide(
    const std::string & str,
    DominantSide fallback = DominantSide::kRight) noexcept;

  /**
   * @brief Compute conservative axis-aligned bounding radius around a person outside which cost < cutoff.
   */
  double computePersonInfluenceRadius(const ProxemicPersonState & person) const noexcept;

  /**
   * @brief Evaluate normalized dual-Gaussian value Phi_i(q) in [0, 1] per Eq. (3.1)-(3.2) and variations (a)-(c).
   */
  double evaluateDualGaussianPhi(
    const Eigen::Vector2d & q_world,
    const ProxemicPersonState & person) const noexcept;

  /**
   * @brief Evaluate total Nav2 cost [0..254] induced by a single person (Dual-Gaussian + Intimate + IPS) at q_world.
   */
  unsigned char evaluatePersonCost(
    const Eigen::Vector2d & q_world,
    const ProxemicPersonState & person) const noexcept;

  /**
   * @brief Evaluate collective O-Space / p-Space Nav2 cost [0..254] induced by a social group at q_world.
   */
  unsigned char evaluateGroupCost(
    const Eigen::Vector2d & q_world,
    const CollectiveGroupZone & group) const noexcept;

private:
  ProxemicModelConfig config_;
};

}  // namespace nav2_proxemic_layer

#endif  // NAV2_PROXEMIC_LAYER__PROXEMIC_MATH_HPP_

