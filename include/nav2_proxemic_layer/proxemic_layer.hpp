#ifndef NAV2_PROXEMIC_LAYER__PROXEMIC_LAYER_HPP_
#define NAV2_PROXEMIC_LAYER__PROXEMIC_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_proxemic_layer/proxemic_math.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "people_msgs/msg/people.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

namespace nav2_proxemic_layer
{

class ProxemicLayer : public nav2_costmap_2d::Layer
{
public:
  ProxemicLayer() = default;
  ~ProxemicLayer() override = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) override;

  void reset() override;
  void onFootprintChanged() override {}
  bool isClearable() override { return false; }

private:
  void refreshParameters();
  void onPeopleReceived(const people_msgs::msg::People::SharedPtr msg);

  std::mutex data_mutex_;
  people_msgs::msg::People latest_people_msg_;
  rclcpp::Time last_msg_receive_time_{0, 0, RCL_ROS_TIME};
  bool has_people_msg_ = false;

  std::vector<ProxemicPersonState> transformed_people_;
  std::vector<CollectiveGroupZone> active_groups_;

  ProxemicZoneEvaluator evaluator_;
  std::string people_topic_ = "/people";
  double people_timeout_s_ = 1.5;
  double transform_tolerance_s_ = 0.25;
  bool publish_occgrid_ = false;

  double prev_min_x_ = 1e30;
  double prev_min_y_ = 1e30;
  double prev_max_x_ = -1e30;
  double prev_max_y_ = -1e30;
  bool had_bounds_ = false;
  bool grid_was_nonempty_ = false;

  rclcpp::Subscription<people_msgs::msg::People>::SharedPtr people_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
};

}  // namespace nav2_proxemic_layer

#endif  // NAV2_PROXEMIC_LAYER__PROXEMIC_LAYER_HPP_

