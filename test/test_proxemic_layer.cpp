#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_proxemic_layer/proxemic_math.hpp"

namespace nav2_proxemic_layer
{
namespace
{

TEST(ProxemicLayerMathTest, SeamContinuityAndMovingFrontElongation)
{
  ProxemicModelConfig cfg;
  cfg.sigma_x_sq = 0.23;
  cfg.front_elongation_ratio = 4.0;
  cfg.enable_velocity_scaling = false;
  cfg.dominant_side_offset_m = 0.0;  // Isolate pure Eq. 3.1/3.2 first
  ProxemicZoneEvaluator eval(cfg);

  ProxemicPersonState ped;
  ped.position = Eigen::Vector2d(0.0, 0.0);
  ped.velocity = Eigen::Vector2d(0.8, 0.0);  // Walking along +X
  ped.yaw = 0.0;
  ped.has_orientation = true;
  ped.is_stationary = false;

  // 1. Exact C^1 continuity across front/rear boundary y_local = 0 (here x = 0, y = 0.5m)
  const double phi_front_eps = eval.evaluateDualGaussianPhi(Eigen::Vector2d(+1e-6, 0.5), ped);
  const double phi_rear_eps = eval.evaluateDualGaussianPhi(Eigen::Vector2d(-1e-6, 0.5), ped);
  EXPECT_NEAR(phi_front_eps, phi_rear_eps, 1e-5);

  // 2. Front elongation: at 0.8m in front (+X) Phi must be strictly higher than 0.8m behind (-X)
  const double phi_front = eval.evaluateDualGaussianPhi(Eigen::Vector2d(+0.8, 0.0), ped);
  const double phi_rear = eval.evaluateDualGaussianPhi(Eigen::Vector2d(-0.8, 0.0), ped);
  EXPECT_GT(phi_front, phi_rear);

  // Check exact formula values:
  // Front: exp(-0.5 * 0.8^2 / (4 * 0.23)) = exp(-0.32 / 0.92)
  // Rear:  exp(-0.5 * 0.8^2 / 0.23)       = exp(-0.32 / 0.23)
  EXPECT_NEAR(phi_front, std::exp(-0.32 / 0.92), 1e-6);
  EXPECT_NEAR(phi_rear, std::exp(-0.32 / 0.23), 1e-6);
}

TEST(ProxemicLayerMathTest, StationaryInversionElongatesRearZone)
{
  ProxemicModelConfig cfg;
  cfg.sigma_x_sq = 0.23;
  cfg.dominant_side_offset_m = 0.0;
  cfg.invert_when_stationary = true;
  ProxemicZoneEvaluator eval(cfg);

  ProxemicPersonState ped;
  ped.position = Eigen::Vector2d(0.0, 0.0);
  ped.velocity = Eigen::Vector2d::Zero();
  ped.yaw = 0.0;  // Facing +X while standing still
  ped.has_orientation = true;
  ped.is_stationary = true;

  // Variation (b) (Neggers et al., 2022): when standing still, rear (-X) is elongated > front (+X)!
  const double phi_front = eval.evaluateDualGaussianPhi(Eigen::Vector2d(+0.8, 0.0), ped);
  const double phi_rear = eval.evaluateDualGaussianPhi(Eigen::Vector2d(-0.8, 0.0), ped);
  EXPECT_GT(phi_rear, phi_front);
}

TEST(ProxemicLayerMathTest, DominantSideAllowsCloserApproachOnDominantHand)
{
  ProxemicModelConfig cfg;
  cfg.sigma_x_sq = 0.23;
  cfg.dominant_side_offset_m = 0.10;
  ProxemicZoneEvaluator eval(cfg);

  ProxemicPersonState ped;
  ped.position = Eigen::Vector2d(0.0, 0.0);
  ped.velocity = Eigen::Vector2d(0.6, 0.0);  // Facing +X -> right side is -Y, left side is +Y
  ped.yaw = 0.0;
  ped.has_orientation = true;
  ped.is_stationary = false;
  ped.dominant_side = DominantSide::kRight;

  // At symmetric lateral distance 0.65m: right (dominant) side must have LOWER cost than left side!
  const double phi_right_dom = eval.evaluateDualGaussianPhi(Eigen::Vector2d(0.0, -0.65), ped);
  const double phi_left_nondom = eval.evaluateDualGaussianPhi(Eigen::Vector2d(0.0, +0.65), ped);
  EXPECT_LT(phi_right_dom, phi_left_nondom);
}

TEST(ProxemicLayerMathTest, IpsConeAndCollectiveOSpaceAndCpuBudget)
{
  ProxemicModelConfig cfg;
  cfg.enable_ips = true;
  cfg.ips_width_m = 1.0;
  cfg.ips_max_length_m = 4.5;
  cfg.ips_peak_cost = 220;
  cfg.enable_collective_zones = true;
  cfg.o_space_cost = 248;
  ProxemicZoneEvaluator eval(cfg);

  ProxemicPersonState ped;
  ped.position = Eigen::Vector2d(0.0, 0.0);
  ped.velocity = Eigen::Vector2d(1.0, 0.0);
  ped.yaw = 0.0;
  ped.is_stationary = false;

  // Point at x = 3.0m, y = 0.2m (inside 1.0m wide x 4.5m long IPS corridor) has non-zero IPS cost
  const unsigned char c_inside_ips = eval.evaluatePersonCost(Eigen::Vector2d(3.0, 0.2), ped);
  const unsigned char c_outside_ips = eval.evaluatePersonCost(Eigen::Vector2d(3.0, 0.8), ped);
  EXPECT_GT(c_inside_ips, 50);
  EXPECT_EQ(c_outside_ips, 0);

  // Collective O-Space center cost
  CollectiveGroupZone grp;
  grp.group_id = "g0001";
  grp.o_space_center = Eigen::Vector2d(2.0, 2.0);
  grp.o_space_radius = 0.60;
  grp.p_space_radius = 1.20;
  EXPECT_EQ(eval.evaluateGroupCost(Eigen::Vector2d(2.0, 2.0), grp), 248);
  EXPECT_GT(eval.evaluateGroupCost(Eigen::Vector2d(2.0, 2.85), grp), 10);
  EXPECT_EQ(eval.evaluateGroupCost(Eigen::Vector2d(2.0, 4.0), grp), 0);

  // Numerical NaN safety
  ProxemicPersonState nan_ped;
  nan_ped.position = Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 0.0);
  EXPECT_EQ(eval.evaluatePersonCost(Eigen::Vector2d(0.0, 0.0), nan_ped), 0);

  // CPU 10Hz Benchmark: 200x200 costmap (10m x 10m @ 0.05m/cell) with 10 simultaneous pedestrians
  nav2_costmap_2d::Costmap2D grid(200, 200, 0.05, -5.0, -5.0, 0);
  std::vector<ProxemicPersonState> crowd(10, ped);
  for (int k = 0; k < 10; ++k) {
    crowd[static_cast<size_t>(k)].position = Eigen::Vector2d(-3.0 + 0.6 * k, -2.0 + 0.4 * k);
  }

  const auto t0 = std::chrono::steady_clock::now();
  for (const auto & p : crowd) {
    const double r = eval.computePersonInfluenceRadius(p);
    int i0 = 0, j0 = 0, i1 = 0, j1 = 0;
    grid.worldToMapNoBounds(p.position.x() - r, p.position.y() - r, i0, j0);
    grid.worldToMapNoBounds(p.position.x() + r, p.position.y() + r, i1, j1);
    i0 = std::max(0, i0);
    j0 = std::max(0, j0);
    i1 = std::min(199, i1);
    j1 = std::min(199, j1);
    for (int j = j0; j <= j1; ++j) {
      for (int i = i0; i <= i1; ++i) {
        double wx = 0.0, wy = 0.0;
        grid.mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
        const unsigned char c = eval.evaluatePersonCost(Eigen::Vector2d(wx, wy), p);
        if (c > grid.getCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j))) {
          grid.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j), c);
        }
      }
    }
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  // Must easily finish well below 25ms (10Hz period = 100ms)
  EXPECT_LT(elapsed_ms, 25.0);
}

}  // namespace
}  // namespace nav2_proxemic_layer

