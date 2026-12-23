#ifndef IRC_ROVER_TERRAIN_COSTMAP__TERRAIN_COSTMAP_LAYER_HPP_
#define IRC_ROVER_TERRAIN_COSTMAP__TERRAIN_COSTMAP_LAYER_HPP_
#include <memory>
#include <mutex>
#include <array>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <Eigen/Geometry>
namespace irc_rover_terrain_costmap {
class TerrainCostmapLayer : public nav2_costmap_2d::Layer {
public:
  void onInitialize() override;
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;
  void reset() override;
  bool isClearable() override {return true;}
  void activate() override {enabled_ = true;}
  void deactivate() override {enabled_ = false;}
private:
  void terrainCallback(grid_map_msgs::msg::GridMap::ConstSharedPtr msg);
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr terrain_sub_;
  std::mutex mutex_;
  grid_map::GridMap map_;
  Eigen::Isometry3d map_to_global_ = Eigen::Isometry3d::Identity();
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  std::array<double, 4> bounds_{};
  bool have_map_{false};
  double robot_x_{0}, robot_y_{0}, robot_yaw_{0};
  double timeout_{0.5}, difficult_cost_{180.0}, lethal_cost_{254.0};
};
}
#endif
