#include "nav2_proxemic_layer/proxemic_layer.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace nav2_proxemic_layer
{

namespace
{
rcl_interfaces::msg::ParameterDescriptor makeDoubleDesc(
  const std::string & desc_text, double min_v, double max_v)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = desc_text;
  rcl_interfaces::msg::FloatingPointRange r;
  r.from_value = min_v;
  r.to_value = max_v;
  r.step = 0.0;
  d.floating_point_range.push_back(r);
  return d;
}

rcl_interfaces::msg::ParameterDescriptor makeIntDesc(
  const std::string & desc_text, int min_v, int max_v)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = desc_text;
  rcl_interfaces::msg::IntegerRange r;
  r.from_value = min_v;
  r.to_value = max_v;
  r.step = 1;
  d.integer_range.push_back(r);
  return d;
}

rcl_interfaces::msg::ParameterDescriptor makeSimpleDesc(
  const std::string & desc_text, bool read_only = false)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = desc_text;
  d.read_only = read_only;
  return d;
}
}  // namespace

void ProxemicLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock LifecycleNode in ProxemicLayer::onInitialize");
  }

  auto declareDescribed = [this, &node](
    const std::string & param_name,
    const rclcpp::ParameterValue & value,
    const rcl_interfaces::msg::ParameterDescriptor & desc)
  {
    const std::string full_name = getFullName(param_name);
    if (!node->has_parameter(full_name)) {
      local_params_.insert(full_name);
      node->declare_parameter(full_name, value, desc);
    }
  };

  declareDescribed("enabled", rclcpp::ParameterValue(true),
    makeSimpleDesc("Ativa/desativa o carimbo das zonas proxemicas no Costmap2D."));
  declareDescribed("people_topic", rclcpp::ParameterValue(std::string("/people")),
    makeSimpleDesc("Topico people_msgs/People de entrada publicado pelo pedestrian_tracker_node.", true));
  declareDescribed("people_timeout_s", rclcpp::ParameterValue(1.5),
    makeDoubleDesc("Tempo maximo (s) sem receber novas mensagens em /people antes de limpar as zonas.", 0.1, 10.0));
  declareDescribed("transform_tolerance", rclcpp::ParameterValue(0.25),
    makeDoubleDesc("Tolerancia temporal TF (s) ao transformar posicoes/velocidades para o global_frame do costmap.", 0.01, 2.0));
  declareDescribed("publish_occgrid", rclcpp::ParameterValue(true),
    makeSimpleDesc("Publica OccupancyGrid isolado em ~/proxemic_grid (Transient Local) para inspecao no RViz.", true));

  declareDescribed("amplitude", rclcpp::ParameterValue(255.0),
    makeDoubleDesc("Custo maximo A no pico da mistura de Gaussianas proxemicas (escala Costmap2D [1, 255]).", 1.0, 255.0));
  declareDescribed("cutoff", rclcpp::ParameterValue(5.0),
    makeDoubleDesc("Custo minimo de corte C_cut abaixo do qual a cauda Gaussiana e truncada para zero.", 1.0, 120.0));
  declareDescribed("sigma_x_sq", rclcpp::ParameterValue(0.23),
    makeDoubleDesc("Variancia lateral base sigma_x^2 (m^2) da zona pessoal de Hall (0.46/2 = 0.23 m^2).", 0.03, 2.50));
  declareDescribed("context_scale_factor", rclcpp::ParameterValue(1.0),
    makeDoubleDesc("Fator multiplicador global de contexto sobre sigma_x^2 (ex.: corredores estreitos vs saloes).", 0.25, 3.0));
  declareDescribed("front_elongation_ratio", rclcpp::ParameterValue(4.0),
    makeDoubleDesc("Razao base de alongamento frontal sigma_{y,F}^2 / sigma_x^2 (4.0 reproduz oval 2x mais longa a frente).", 1.0, 12.0));
  declareDescribed("enable_velocity_scaling", rclcpp::ParameterValue(true),
    makeSimpleDesc("Dilata progressivamente o semieixo frontal da zona proxemica proporcionalmente a velocidade |v| do pedestre."));
  declareDescribed("velocity_elongation_gain", rclcpp::ParameterValue(0.50),
    makeDoubleDesc("Ganho cinematica k_v (s/m) que alonga a Gaussiana frontal conforme |v| cresce.", 0.0, 3.0));
  declareDescribed("stationary_vel_threshold", rclcpp::ParameterValue(0.12),
    makeDoubleDesc("Velocidade (m/s) abaixo da qual o pedestre e tratado como parado.", 0.01, 0.80));

  declareDescribed("dominant_side", rclcpp::ParameterValue(std::string("right")),
    makeSimpleDesc("Lado dominante da pessoa ('right', 'left' ou 'none'); estreita a zona pessoal nesse lado."));
  declareDescribed("dominant_side_offset", rclcpp::ParameterValue(0.08),
    makeDoubleDesc("Deslocamento ortogonal (m) do centro Gaussiano na direcao oposta ao lado dominante (Fig. 23).", 0.0, 0.45));
  declareDescribed("invert_when_stationary", rclcpp::ParameterValue(true),
    makeSimpleDesc("Quando o pedestre esta parado, alonga levemente a zona traseira (surpresa pelas costas) em vez da frontal."));

  declareDescribed("intimate_radius", rclcpp::ParameterValue(0.45),
    makeDoubleDesc("Raio da zona intima intransponivel de Hall (m) ao redor do centroide do pedestre.", 0.0, 1.20));
  declareDescribed("intimate_zone_cost", rclcpp::ParameterValue(252),
    makeIntDesc("Custo imposto dentro de intimate_radius (252 = maximo nao-letal antes de INSCRIBED 253 e LETHAL 254).", 100, 254));

  declareDescribed("enable_ips", rclcpp::ParameterValue(false),
    makeSimpleDesc("Ativa o cone frontal estendido Information Process Space (IPS) para navegacao antecipatoria."));
  declareDescribed("ips_half_angle_rad", rclcpp::ParameterValue(0.785398163),
    makeDoubleDesc("Semi-angulo de abertura (rad) do setor frontal IPS.", 0.15, 1.57));
  declareDescribed("ips_width", rclcpp::ParameterValue(1.00),
    makeDoubleDesc("Largura lateral (m) do envelope IPS a frente do pedestre em movimento.", 0.20, 3.0));
  declareDescribed("ips_max_length", rclcpp::ParameterValue(4.50),
    makeDoubleDesc("Comprimento maximo (m) do envelope IPS a frente do pedestre.", 0.50, 10.0));
  declareDescribed("ips_scale_length_by_velocity", rclcpp::ParameterValue(false),
    makeSimpleDesc("Escala o alcance longitudinal do IPS por |v| * ips_time_horizon."));
  declareDescribed("ips_time_horizon", rclcpp::ParameterValue(3.5),
    makeDoubleDesc("Horizonte temporal (s) usado quando ips_scale_length_by_velocity=true.", 0.5, 10.0));
  declareDescribed("ips_peak_cost", rclcpp::ParameterValue(220),
    makeIntDesc("Custo maximo no nucleo do Information Process Space [1, 254].", 1, 254));

  declareDescribed("enable_collective_zones", rclcpp::ParameterValue(true),
    makeSimpleDesc("Renderiza zonas coletivas O-Space e p-Space quando F-formations (grupos) sao detectados."));
  declareDescribed("o_space_cost", rclcpp::ParameterValue(248),
    makeIntDesc("Custo no interior do O-Space conversacional para evitar que o robo corte pelo meio do grupo.", 50, 254));
  declareDescribed("p_space_peak_cost", rclcpp::ParameterValue(180),
    makeIntDesc("Custo maximo no anel periferico p-Space ao redor dos integrantes do grupo.", 20, 254));

  refreshParameters();

  // Best-effort volatile QoS seamlessly receives from both RELIABLE and SensorDataQoS publishers
  auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
  people_sub_ = node->create_subscription<people_msgs::msg::People>(
    people_topic_, sub_qos,
    std::bind(&ProxemicLayer::onPeopleReceived, this, std::placeholders::_1));

  if (publish_occgrid_) {
    auto grid_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    grid_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>("proxemic_grid", grid_qos);
    grid_pub_->on_activate();
  }

  current_ = true;
  RCLCPP_INFO(
    logger_, "ProxemicLayer initialized (people_topic='%s', sigma_x_sq=%.3f, invert_still=%d)",
    people_sub_->get_topic_name(), evaluator_.getConfig().sigma_x_sq,
    evaluator_.getConfig().invert_when_stationary);
}

void ProxemicLayer::refreshParameters()
{
  auto node = node_.lock();
  if (!node) {
    return;
  }

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".people_topic", people_topic_);
  node->get_parameter(name_ + ".people_timeout_s", people_timeout_s_);
  node->get_parameter(name_ + ".transform_tolerance", transform_tolerance_s_);
  node->get_parameter(name_ + ".publish_occgrid", publish_occgrid_);

  ProxemicModelConfig cfg = evaluator_.getConfig();
  node->get_parameter(name_ + ".amplitude", cfg.amplitude);
  node->get_parameter(name_ + ".cutoff", cfg.cutoff_cost);
  node->get_parameter(name_ + ".sigma_x_sq", cfg.sigma_x_sq);
  node->get_parameter(name_ + ".context_scale_factor", cfg.context_scale_factor);
  node->get_parameter(name_ + ".front_elongation_ratio", cfg.front_elongation_ratio);
  node->get_parameter(name_ + ".enable_velocity_scaling", cfg.enable_velocity_scaling);
  node->get_parameter(name_ + ".velocity_elongation_gain", cfg.velocity_elongation_gain);
  node->get_parameter(name_ + ".stationary_vel_threshold", cfg.stationary_vel_threshold);

  std::string dom_str = "right";
  node->get_parameter(name_ + ".dominant_side", dom_str);
  cfg.default_dominant_side = ProxemicZoneEvaluator::parseDominantSide(dom_str);
  node->get_parameter(name_ + ".dominant_side_offset", cfg.dominant_side_offset_m);
  node->get_parameter(name_ + ".invert_when_stationary", cfg.invert_when_stationary);

  int intimate_cost = 252;
  node->get_parameter(name_ + ".intimate_radius", cfg.intimate_radius_m);
  node->get_parameter(name_ + ".intimate_zone_cost", intimate_cost);
  cfg.intimate_zone_cost = static_cast<unsigned char>(std::clamp(intimate_cost, 1, 254));

  int ips_cost = 220;
  node->get_parameter(name_ + ".enable_ips", cfg.enable_ips);
  node->get_parameter(name_ + ".ips_half_angle_rad", cfg.ips_half_angle_rad);
  node->get_parameter(name_ + ".ips_width", cfg.ips_width_m);
  node->get_parameter(name_ + ".ips_max_length", cfg.ips_max_length_m);
  node->get_parameter(name_ + ".ips_scale_length_by_velocity", cfg.ips_scale_length_by_velocity);
  node->get_parameter(name_ + ".ips_time_horizon", cfg.ips_time_horizon_s);
  node->get_parameter(name_ + ".ips_peak_cost", ips_cost);
  cfg.ips_peak_cost = static_cast<unsigned char>(std::clamp(ips_cost, 1, 254));

  int o_cost = 248;
  int p_cost = 180;
  node->get_parameter(name_ + ".enable_collective_zones", cfg.enable_collective_zones);
  node->get_parameter(name_ + ".o_space_cost", o_cost);
  node->get_parameter(name_ + ".p_space_peak_cost", p_cost);
  cfg.o_space_cost = static_cast<unsigned char>(std::clamp(o_cost, 1, 254));
  cfg.p_space_peak_cost = static_cast<unsigned char>(std::clamp(p_cost, 1, 254));

  evaluator_.setConfig(cfg);
}

void ProxemicLayer::onPeopleReceived(const people_msgs::msg::People::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_people_msg_ = *msg;
  last_msg_receive_time_ = clock_->now();
  has_people_msg_ = true;
}

void ProxemicLayer::reset()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_people_msg_.people.clear();
  transformed_people_.clear();
  active_groups_.clear();
  has_people_msg_ = false;
  current_ = true;
}

void ProxemicLayer::updateBounds(
  double /*robot_x*/,
  double /*robot_y*/,
  double /*robot_yaw*/,
  double * min_x,
  double * min_y,
  double * max_x,
  double * max_y)
{
  current_ = true;
  if (!enabled_) {
    return;
  }

  refreshParameters();

  // Include previous cycle's bounds so moving/disappearing proxemic zones are cleared cleanly
  if (had_bounds_) {
    *min_x = std::min(*min_x, prev_min_x_);
    *min_y = std::min(*min_y, prev_min_y_);
    *max_x = std::max(*max_x, prev_max_x_);
    *max_y = std::max(*max_y, prev_max_y_);
    had_bounds_ = false;
  }

  people_msgs::msg::People msg_copy;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!has_people_msg_) {
      transformed_people_.clear();
      active_groups_.clear();
      return;
    }
    const double age = (clock_->now() - last_msg_receive_time_).seconds();
    if (people_timeout_s_ > 0.0 && age > people_timeout_s_) {
      transformed_people_.clear();
      active_groups_.clear();
      return;
    }
    msg_copy = latest_people_msg_;
  }

  transformed_people_.clear();
  active_groups_.clear();
  if (msg_copy.people.empty()) {
    return;
  }

  const std::string global_frame = layered_costmap_->getGlobalFrameID();
  const std::string src_frame =
    msg_copy.header.frame_id.empty() ? global_frame : msg_copy.header.frame_id;

  geometry_msgs::msg::TransformStamped tf_stamped;
  double rot_yaw = 0.0;
  if (src_frame != global_frame) {
    if (!tf_) {
      return;
    }
    try {
      tf_stamped = tf_->lookupTransform(
        global_frame, src_frame, tf2::TimePointZero,
        tf2::durationFromSec(std::max(0.05, transform_tolerance_s_)));
      rot_yaw = tf2::getYaw(tf_stamped.transform.rotation);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 3000,
        "ProxemicLayer failed TF %s -> %s: %s",
        src_frame.c_str(), global_frame.c_str(), ex.what());
      return;
    }
  } else {
    tf_stamped.transform.rotation.w = 1.0;
  }

  const double cos_r = std::cos(rot_yaw);
  const double sin_r = std::sin(rot_yaw);
  const double tx = tf_stamped.transform.translation.x;
  const double ty = tf_stamped.transform.translation.y;

  auto transformPoint2D = [cos_r, sin_r, tx, ty](double x, double y) -> Eigen::Vector2d {
    return Eigen::Vector2d(cos_r * x - sin_r * y + tx, sin_r * x + cos_r * y + ty);
  };
  auto rotateVec2D = [cos_r, sin_r](double vx, double vy) -> Eigen::Vector2d {
    return Eigen::Vector2d(cos_r * vx - sin_r * vy, sin_r * vx + cos_r * vy);
  };

  std::unordered_map<std::string, CollectiveGroupZone> group_map;
  double cycle_min_x = 1e30, cycle_min_y = 1e30;
  double cycle_max_x = -1e30, cycle_max_y = -1e30;

  for (const auto & p : msg_copy.people) {
    if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y)) {
      continue;
    }

    ProxemicPersonState st;
    st.id = p.name;
    st.position = transformPoint2D(p.position.x, p.position.y);
    st.velocity = (std::isfinite(p.velocity.x) && std::isfinite(p.velocity.y))
                    ? rotateVec2D(p.velocity.x, p.velocity.y)
                    : Eigen::Vector2d::Zero();
    st.dominant_side = evaluator_.getConfig().default_dominant_side;

    const double speed = st.velocity.norm();
    st.is_stationary = (speed < evaluator_.getConfig().stationary_vel_threshold);
    st.has_orientation = !st.is_stationary;
    st.yaw = !st.is_stationary ? std::atan2(st.velocity.y(), st.velocity.x()) : 0.0;

    // Parse optional proxemic & group tags attached by pedestrian_tracker_node
    std::string g_id;
    double g_ox = 0.0, g_oy = 0.0, g_orad = 0.60, g_prad = 1.20;
    bool has_g_center = false;
    bool is_detected = true;

    const size_t ntags = std::min(p.tagnames.size(), p.tags.size());
    for (size_t k = 0; k < ntags; ++k) {
      const auto & key = p.tagnames[k];
      const auto & val = p.tags[k];
      try {
        if (key == "detected") {
          is_detected = !(val == "false" || val == "0");
        } else if (key == "yaw") {
          st.yaw = std::stod(val) + rot_yaw;
        } else if (key == "has_orientation") {
          st.has_orientation = (val == "1" || val == "true");
        } else if (key == "is_stationary") {
          st.is_stationary = (val == "1" || val == "true");
        } else if (key == "dominant_side") {
          st.dominant_side =
            ProxemicZoneEvaluator::parseDominantSide(val, st.dominant_side);
        } else if (key == "group_id") {
          g_id = val;
        } else if (key == "group_ox") {
          g_ox = std::stod(val);
          has_g_center = true;
        } else if (key == "group_oy") {
          g_oy = std::stod(val);
        } else if (key == "group_oradius") {
          g_orad = std::stod(val);
        } else if (key == "group_pradius") {
          g_prad = std::stod(val);
        }
      } catch (const std::exception &) {
      }
    }

    if (!is_detected) {
      continue;
    }

    const double r = evaluator_.computePersonInfluenceRadius(st);
    cycle_min_x = std::min(cycle_min_x, st.position.x() - r);
    cycle_min_y = std::min(cycle_min_y, st.position.y() - r);
    cycle_max_x = std::max(cycle_max_x, st.position.x() + r);
    cycle_max_y = std::max(cycle_max_y, st.position.y() + r);

    transformed_people_.push_back(std::move(st));

    if (!g_id.empty() && has_g_center && evaluator_.getConfig().enable_collective_zones) {
      if (group_map.find(g_id) == group_map.end()) {
        CollectiveGroupZone gz;
        gz.group_id = g_id;
        gz.o_space_center = transformPoint2D(g_ox, g_oy);
        gz.o_space_radius = g_orad;
        gz.p_space_radius = g_prad;
        group_map.emplace(g_id, gz);

        const double gr = gz.p_space_radius * 1.35;
        cycle_min_x = std::min(cycle_min_x, gz.o_space_center.x() - gr);
        cycle_min_y = std::min(cycle_min_y, gz.o_space_center.y() - gr);
        cycle_max_x = std::max(cycle_max_x, gz.o_space_center.x() + gr);
        cycle_max_y = std::max(cycle_max_y, gz.o_space_center.y() + gr);
      }
    }
  }

  for (auto & [gid, gz] : group_map) {
    active_groups_.push_back(std::move(gz));
  }

  if (!transformed_people_.empty()) {
    *min_x = std::min(*min_x, cycle_min_x);
    *min_y = std::min(*min_y, cycle_min_y);
    *max_x = std::max(*max_x, cycle_max_x);
    *max_y = std::max(*max_y, cycle_max_y);

    prev_min_x_ = cycle_min_x;
    prev_min_y_ = cycle_min_y;
    prev_max_x_ = cycle_max_x;
    prev_max_y_ = cycle_max_y;
    had_bounds_ = true;
  }
}

void ProxemicLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i,
  int min_j,
  int max_i,
  int max_j)
{
  current_ = true;
  if (!enabled_) {
    return;
  }

  const int size_x = static_cast<int>(master_grid.getSizeInCellsX());
  const int size_y = static_cast<int>(master_grid.getSizeInCellsY());
  const double res = master_grid.getResolution();
  if (size_x <= 0 || size_y <= 0 || res <= 1e-6) {
    return;
  }

  const bool pub_grid = (publish_occgrid_ && grid_pub_ && grid_pub_->is_activated());
  if (transformed_people_.empty()) {
    if (pub_grid && grid_was_nonempty_) {
      nav_msgs::msg::OccupancyGrid empty_grid;
      empty_grid.header.stamp = clock_->now();
      empty_grid.header.frame_id = layered_costmap_->getGlobalFrameID();
      empty_grid.info.width = static_cast<uint32_t>(size_x);
      empty_grid.info.height = static_cast<uint32_t>(size_y);
      empty_grid.info.resolution = static_cast<float>(res);
      empty_grid.info.origin.position.x = master_grid.getOriginX();
      empty_grid.info.origin.position.y = master_grid.getOriginY();
      empty_grid.info.origin.orientation.w = 1.0;
      empty_grid.data.assign(static_cast<size_t>(size_x * size_y), 0);
      grid_pub_->publish(empty_grid);
      grid_was_nonempty_ = false;
    }
    return;
  }

  min_i = std::clamp(min_i, 0, size_x);
  min_j = std::clamp(min_j, 0, size_y);
  max_i = std::clamp(max_i, 0, size_x);
  max_j = std::clamp(max_j, 0, size_y);

  nav_msgs::msg::OccupancyGrid occ_grid;
  if (pub_grid) {
    occ_grid.header.stamp = clock_->now();
    occ_grid.header.frame_id = layered_costmap_->getGlobalFrameID();
    occ_grid.info.width = static_cast<uint32_t>(size_x);
    occ_grid.info.height = static_cast<uint32_t>(size_y);
    occ_grid.info.resolution = static_cast<float>(res);
    occ_grid.info.origin.position.x = master_grid.getOriginX();
    occ_grid.info.origin.position.y = master_grid.getOriginY();
    occ_grid.info.origin.orientation.w = 1.0;
    occ_grid.data.assign(static_cast<size_t>(size_x * size_y), 0);
  }

  // 1. Stamp individual proxemic zones within each person's tight bounding box
  for (const auto & person : transformed_people_) {
    const double r = evaluator_.computePersonInfluenceRadius(person);
    int px0 = 0, py0 = 0, px1 = 0, py1 = 0;
    master_grid.worldToMapNoBounds(person.position.x() - r, person.position.y() - r, px0, py0);
    master_grid.worldToMapNoBounds(person.position.x() + r, person.position.y() + r, px1, py1);

    const int i_start = std::max(min_i, px0);
    const int i_end = std::min(max_i, px1 + 1);
    const int j_start = std::max(min_j, py0);
    const int j_end = std::min(max_j, py1 + 1);

    for (int j = j_start; j < j_end; ++j) {
      for (int i = i_start; i < i_end; ++i) {
        const unsigned char old_cost =
          master_grid.getCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j));
        if (old_cost == nav2_costmap_2d::NO_INFORMATION) {
          continue;
        }

        double wx = 0.0, wy = 0.0;
        master_grid.mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
        const unsigned char prox_cost =
          evaluator_.evaluatePersonCost(Eigen::Vector2d(wx, wy), person);
        if (prox_cost == 0) {
          continue;
        }

        if (prox_cost > old_cost) {
          master_grid.setCost(
            static_cast<unsigned int>(i), static_cast<unsigned int>(j), prox_cost);
        }
        if (pub_grid) {
          const size_t gidx = static_cast<size_t>(j * size_x + i);
          const int8_t scaled = static_cast<int8_t>(std::min(100, static_cast<int>(prox_cost) * 100 / 254));
          occ_grid.data[gidx] = std::max(occ_grid.data[gidx], scaled);
        }
      }
    }
  }

  // 2. Stamp collective O-Space / p-Space zones
  for (const auto & grp : active_groups_) {
    const double gr = grp.p_space_radius * 1.35;
    int gx0 = 0, gy0 = 0, gx1 = 0, gy1 = 0;
    master_grid.worldToMapNoBounds(grp.o_space_center.x() - gr, grp.o_space_center.y() - gr, gx0, gy0);
    master_grid.worldToMapNoBounds(grp.o_space_center.x() + gr, grp.o_space_center.y() + gr, gx1, gy1);

    const int i_start = std::max(min_i, gx0);
    const int i_end = std::min(max_i, gx1 + 1);
    const int j_start = std::max(min_j, gy0);
    const int j_end = std::min(max_j, gy1 + 1);

    for (int j = j_start; j < j_end; ++j) {
      for (int i = i_start; i < i_end; ++i) {
        const unsigned char old_cost =
          master_grid.getCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j));
        if (old_cost == nav2_costmap_2d::NO_INFORMATION) {
          continue;
        }

        double wx = 0.0, wy = 0.0;
        master_grid.mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
        const unsigned char gcost =
          evaluator_.evaluateGroupCost(Eigen::Vector2d(wx, wy), grp);
        if (gcost == 0) {
          continue;
        }

        if (gcost > old_cost) {
          master_grid.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j), gcost);
        }
        if (pub_grid) {
          const size_t gidx = static_cast<size_t>(j * size_x + i);
          const int8_t scaled = static_cast<int8_t>(std::min(100, static_cast<int>(gcost) * 100 / 254));
          occ_grid.data[gidx] = std::max(occ_grid.data[gidx], scaled);
        }
      }
    }
  }

  if (pub_grid) {
    grid_pub_->publish(occ_grid);
    grid_was_nonempty_ = true;
  }
}

}  // namespace nav2_proxemic_layer

PLUGINLIB_EXPORT_CLASS(nav2_proxemic_layer::ProxemicLayer, nav2_costmap_2d::Layer)

