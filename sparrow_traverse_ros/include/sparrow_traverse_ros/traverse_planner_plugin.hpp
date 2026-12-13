// Nav2 global planner plugin wrapping sparrow_traverse_core. Replaces Smac Hybrid-A* (decision: replace, not feed).
// UNBUILT on the authoring machine (macOS, no ROS). Written against the Humble nav2_core API and kept free of
// Humble-only APIs: both createPlan signatures are provided (Humble 2-arg, Jazzy 3-arg) WITHOUT `override`,
// so whichever the installed nav2_core declares pure-virtual is satisfied.
#pragma once
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sparrow_traverse/traverse_planner.hpp"
#include "sparrow_traverse_ros/msg/planning_stats.hpp"

namespace sparrow_traverse_ros {

class TraversePlannerPlugin : public nav2_core::GlobalPlanner {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  // Humble signature.
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start, const geometry_msgs::msg::PoseStamped& goal);
  // Jazzy signature (cancel checker is accepted and ignored: the core is bounded by max_expansions instead).
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start, const geometry_msgs::msg::PoseStamped& goal,
                                 std::function<bool()> cancel_checker);

 private:
  void publishStats(const sparrow::TraverseRequest& rq, const sparrow::TraverseResponse& r, bool sunlight);
  rcl_interfaces::msg::SetParametersResult onParameters(const std::vector<rclcpp::Parameter>& params);

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("sparrow_traverse")};
  rclcpp::Clock::SharedPtr clock_;
  std::string name_, global_frame_ = "map";

  std::mutex mutex_;  // planner state is touched by the planner thread and the parameter callback
  std::unique_ptr<sparrow::TraversePlanner> planner_;
  sparrow::Mode mode_ = sparrow::Mode::Fastest;
  bool sunlight_only_ = false;
  double battery_wh_ = -1.0;  // < 0: use the model's initial state of charge

  rclcpp_lifecycle::LifecyclePublisher<sparrow_traverse_ros::msg::PlanningStats>::SharedPtr stats_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_handle_;
};

}  // namespace sparrow_traverse_ros
