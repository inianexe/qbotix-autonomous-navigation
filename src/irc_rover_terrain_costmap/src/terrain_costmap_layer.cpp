#include "irc_rover_terrain_costmap/terrain_costmap_layer.hpp"
#include <algorithm>
#include "irc_rover_terrain_costmap/terrain_cost.hpp"
#include <cmath>
#include <limits>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_ros/buffer.h>
namespace irc_rover_terrain_costmap {
void TerrainCostmapLayer::onInitialize() {
  auto node = node_.lock();
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("input_topic", rclcpp::ParameterValue("/terrain/traversability"));
  declareParameter("stale_timeout", rclcpp::ParameterValue(0.5));
  declareParameter("difficult_cost", rclcpp::ParameterValue(180.0));
  declareParameter("non_traversable_cost", rclcpp::ParameterValue(254.0));
  std::string topic;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".input_topic", topic);
  node->get_parameter(name_ + ".stale_timeout", timeout_);
  node->get_parameter(name_ + ".difficult_cost", difficult_cost_);
  node->get_parameter(name_ + ".non_traversable_cost", lethal_cost_);
  current_ = false;
  terrain_sub_ = node->create_subscription<grid_map_msgs::msg::GridMap>(topic,
    rclcpp::SensorDataQoS(), std::bind(&TerrainCostmapLayer::terrainCallback, this, std::placeholders::_1));
}
void TerrainCostmapLayer::terrainCallback(grid_map_msgs::msg::GridMap::ConstSharedPtr msg) {
  auto node = node_.lock();
  try {
    if (msg->layers.size() != msg->data.size()) {return;}
    grid_map::GridMap incoming;
    if (!grid_map::GridMapRosConverter::fromMessage(*msg, incoming) || !incoming.exists("terrain_class")) {return;}
    auto tf = tf_->lookupTransform(layered_costmap_->getGlobalFrameID(), msg->header.frame_id,
      rclcpp::Time(msg->header.stamp));
    auto & q = tf.transform.rotation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = rotation.normalized().toRotationMatrix();
    pose.translation() = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
    // The terrain frame is gravity aligned. Do not silently project a tilted map.
    if (std::abs(pose.linear()(2, 2)) < 0.999) {return;}
    const auto center = incoming.getPosition();
    const auto half = incoming.getLength() * 0.5;
    std::array<double, 4> next{INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (double x : {center.x() - half.x(), center.x() + half.x()}) {
      for (double y : {center.y() - half.y(), center.y() + half.y()}) {
        Eigen::Vector3d p = pose * Eigen::Vector3d(x, y, 0.0);
        next[0] = std::min(next[0], p.x()); next[1] = std::min(next[1], p.y());
        next[2] = std::max(next[2], p.x()); next[3] = std::max(next[3], p.y());
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    // Keep old and new bounds for one update, so cells left behind are recomputed.
    if (have_map_) {
      next[0] = std::min(next[0], bounds_[0]); next[1] = std::min(next[1], bounds_[1]);
      next[2] = std::max(next[2], bounds_[2]); next[3] = std::max(next[3], bounds_[3]);
    }
    map_ = std::move(incoming); map_to_global_ = pose; bounds_ = next;
    stamp_ = rclcpp::Time(msg->header.stamp); have_map_ = true;
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000, "Terrain rejected: %s", error.what());
  }
}
void TerrainCostmapLayer::updateBounds(double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x, double * max_y) {
  if (!enabled_) {return;}
  std::lock_guard<std::mutex> lock(mutex_);
  robot_x_ = robot_x; robot_y_ = robot_y; robot_yaw_ = robot_yaw;
  const double age = (clock_->now() - stamp_).seconds();
  current_ = have_map_ && age >= -0.1 && age <= timeout_;
  if (!have_map_) {return;}
  *min_x = std::min(*min_x, bounds_[0]); *min_y = std::min(*min_y, bounds_[1]);
  *max_x = std::max(*max_x, bounds_[2]); *max_y = std::max(*max_y, bounds_[3]);
}
void TerrainCostmapLayer::updateCosts(nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_ || !have_map_ || !current_) {return;}
  const auto inverse = map_to_global_.inverse();
  for (int y = std::max(0, min_j); y < std::min(max_j, static_cast<int>(master.getSizeInCellsY())); ++y) {
    for (int x = std::max(0, min_i); x < std::min(max_i, static_cast<int>(master.getSizeInCellsX())); ++x) {
      double wx, wy; master.mapToWorld(x, y, wx, wy);
      const Eigen::Vector3d p = inverse * Eigen::Vector3d(wx, wy, map_to_global_.translation().z());
      grid_map::Index index;
      if (!map_.getIndex(grid_map::Position(p.x(), p.y()), index)) {continue;}
      const float value = map_.at("terrain_class", index);
      // The current occupied footprint has no observable ground beneath the wheels.
      // Preserve the obstacle layer's footprint clearing there, not an unknown hole.
      if (!std::isfinite(value) || value < 0.5f) {
        const double dx = wx - robot_x_, dy = wy - robot_y_;
        const double bx = std::cos(robot_yaw_) * dx + std::sin(robot_yaw_) * dy;
        const double by = -std::sin(robot_yaw_) * dx + std::cos(robot_yaw_) * dy;
        const auto & footprint = getFootprint();
        bool inside = false;
        if (footprint.size() >= 3) {
          for (size_t a = 0, b = footprint.size() - 1; a < footprint.size(); b = a++) {
            const auto & p1 = footprint[a]; const auto & p2 = footprint[b];
            if ((p1.y > by) != (p2.y > by) &&
                bx < (p2.x-p1.x) * (by-p1.y) / (p2.y-p1.y) + p1.x) {inside = !inside;}
          }
        }
        if (inside) {continue;}
      }
      const auto old = master.getCost(x, y);
      master.setCost(x, y, mergeTerrain(old, value, difficult_cost_, lethal_cost_));
    }
  }
  // Next update only needs the current footprint, not all regions ever visited.
  Eigen::Vector3d center = map_to_global_ * Eigen::Vector3d(map_.getPosition().x(), map_.getPosition().y(), 0);
  const auto half = map_.getLength() * 0.5;
  const double radius = half.norm();
  bounds_ = {center.x()-radius, center.y()-radius, center.x()+radius, center.y()+radius};
}
void TerrainCostmapLayer::reset() {
  std::lock_guard<std::mutex> lock(mutex_); have_map_ = false; current_ = false;
}
}
PLUGINLIB_EXPORT_CLASS(irc_rover_terrain_costmap::TerrainCostmapLayer, nav2_costmap_2d::Layer)
