// UNBUILT on the authoring machine (no ROS on macOS): compile and test this in the devcontainer.
// The planning logic itself lives in sparrow_traverse_core and IS unit tested (57 GoogleTest cases).
//
// Safety: this plugin can only REQUEST a path. It cannot move or stop the rover. Stop/safing live on the Teensy;
// mux priority is stop > teleop > Nav2.
#include "sparrow_traverse_ros/traverse_planner_plugin.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sparrow_traverse/grid_file.hpp"

namespace sparrow_traverse_ros {

using sparrow::Mode;
using sparrow::Reject;

void TraversePlannerPlugin::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                                      std::shared_ptr<tf2_ros::Buffer> /*tf*/,
                                      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> /*costmap_ros*/) {
  node_ = parent.lock();
  if (!node_) throw std::runtime_error("sparrow_traverse: parent lifecycle node expired");
  name_ = name;
  logger_ = node_->get_logger();
  clock_ = node_->get_clock();

  auto declare = [&](const std::string& key, const rclcpp::ParameterValue& v) {
    nav2_util::declare_parameter_if_not_declared(node_, name_ + "." + key, v);
  };
  using PV = rclcpp::ParameterValue;
  declare("grid_file", PV(std::string("")));
  declare("global_frame", PV(std::string("map")));
  declare("mode", PV(std::string("fastest")));            // fastest | safest (runtime-settable)
  declare("sunlight_only", PV(false));                    // runtime-settable
  declare("sun_slot_offset", PV(0));                      // runtime-settable mission clock
  declare("battery_wh", PV(-1.0));                        // runtime-settable state of charge; <0 = model initial
  // Slope limits are hard and parameters. 25 vs 30 deg is unresolved project-wide: do not hard-code.
  declare("fastest.climb_deg", PV(25.0));
  declare("fastest.cross_deg", PV(25.0));                 // TBD - placeholder (not specified for Fastest)
  declare("safest.climb_deg", PV(16.0));
  declare("safest.cross_deg", PV(12.0));
  declare("sunlight", PV(false));                         // shadows as hard obstacles by default
  declare("battery.enabled", PV(false));
  declare("battery.initial_wh", PV(330.0));               // all battery numbers: TBD - placeholder, not a measurement
  declare("battery.floor_wh", PV(66.0));
  declare("battery.capacity_wh", PV(330.0));
  declare("battery_eps", PV(0.0));
  declare("search_method", PV(std::string("astar")));     // astar | dijkstra
  declare("max_nodes", PV(2097152));
  declare("max_expansions", PV(0));                       // 0 = unlimited; set from Orin measurements
  declare("r_min_m", PV(1.0));
  declare("output_step_m", PV(0.25));
  declare("reject_on_curvature", PV(true));
  declare("keepout_rects", PV(std::vector<double>{}));    // x0,y0,x1,y1 groups, map-frame metres
  declare("geofence", PV(std::vector<double>{}));         // x,y pairs, >= 3 vertices

  auto getD = [&](const std::string& k) { double v = 0; node_->get_parameter(name_ + "." + k, v); return v; };
  auto getI = [&](const std::string& k) { int64_t v = 0; node_->get_parameter(name_ + "." + k, v); return v; };
  auto getB = [&](const std::string& k) { bool v = false; node_->get_parameter(name_ + "." + k, v); return v; };
  auto getS = [&](const std::string& k) { std::string v; node_->get_parameter(name_ + "." + k, v); return v; };
  auto getV = [&](const std::string& k) { std::vector<double> v; node_->get_parameter(name_ + "." + k, v); return v; };

  global_frame_ = getS("global_frame");
  const std::string gridPath = getS("grid_file");
  if (gridPath.empty()) throw std::runtime_error("sparrow_traverse: parameter '" + name_ + ".grid_file' is required");
  sparrow::HeightGrid grid;
  std::string err;
  if (!sparrow::readGridFile(gridPath, grid, &err)) throw std::runtime_error("sparrow_traverse: " + err);

  sparrow::PlannerSettings st;
  st.fastest.slope = {getD("fastest.climb_deg"), getD("fastest.cross_deg")};
  st.safest.slope = {getD("safest.climb_deg"), getD("safest.cross_deg")};
  const bool dijkstra = (getS("search_method") == "dijkstra");
  for (sparrow::TraverseConfig* c : {&st.fastest, &st.safest}) {
    c->sun.enabled = getB("sunlight");
    c->battery.enabled = getB("battery.enabled");
    c->search.use_heuristic = !dijkstra;
    c->search.max_nodes = static_cast<std::size_t>(getI("max_nodes"));
    c->search.max_expansions = static_cast<std::size_t>(getI("max_expansions"));
  }
  st.battery.initial_wh = getD("battery.initial_wh");
  st.battery.floor_wh = getD("battery.floor_wh");
  st.battery.capacity_wh = getD("battery.capacity_wh");
  st.r_min_m = getD("r_min_m");
  st.output_step_m = getD("output_step_m");
  st.reject_on_curvature = getB("reject_on_curvature");
  st.sun_slot_offset = static_cast<int>(getI("sun_slot_offset"));

  planner_ = std::make_unique<sparrow::TraversePlanner>(std::move(grid), st);
  planner_->setBatteryEps(getD("battery_eps"));
  const auto rects = getV("keepout_rects");
  for (std::size_t i = 0; i + 3 < rects.size(); i += 4) planner_->addKeepoutRect(rects[i], rects[i + 1], rects[i + 2], rects[i + 3]);
  const auto geo = getV("geofence");
  if (geo.size() >= 6) {
    sparrow::Polygon poly;
    for (std::size_t i = 0; i + 1 < geo.size(); i += 2) poly.v.push_back({geo[i], geo[i + 1]});
    planner_->setGeofence(std::move(poly));
  }

  mode_ = (getS("mode") == "safest") ? Mode::Safest : Mode::Fastest;
  sunlight_only_ = getB("sunlight_only");
  battery_wh_ = getD("battery_wh");

  stats_pub_ = node_->create_publisher<sparrow_traverse_ros::msg::PlanningStats>(name_ + "/planning_stats", rclcpp::QoS(10));
  path_pub_ = node_->create_publisher<nav_msgs::msg::Path>(name_ + "/traverse_path", rclcpp::QoS(1).transient_local());
  param_handle_ = node_->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& p) { return onParameters(p); });

  RCLCPP_INFO(logger_, "sparrow_traverse configured: grid %dx%d cell %.2f m from %s", planner_->grid().w, planner_->grid().h,
              planner_->grid().cell, gridPath.c_str());
}

rcl_interfaces::msg::SetParametersResult TraversePlannerPlugin::onParameters(const std::vector<rclcpp::Parameter>& params) {
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& p : params) {
    if (p.get_name() == name_ + ".mode") {
      const std::string v = p.as_string();
      if (v != "fastest" && v != "safest") { res.successful = false; res.reason = "mode must be fastest or safest"; return res; }
      mode_ = (v == "safest") ? Mode::Safest : Mode::Fastest;
    } else if (p.get_name() == name_ + ".sunlight_only") {
      sunlight_only_ = p.as_bool();
    } else if (p.get_name() == name_ + ".sun_slot_offset") {
      if (planner_) planner_->setSunSlotOffset(static_cast<int>(p.as_int()));
    } else if (p.get_name() == name_ + ".battery_wh") {
      battery_wh_ = p.as_double();
    }
  }
  return res;
}

void TraversePlannerPlugin::activate() {
  if (stats_pub_) stats_pub_->on_activate();
  if (path_pub_) path_pub_->on_activate();
}
void TraversePlannerPlugin::deactivate() {
  if (stats_pub_) stats_pub_->on_deactivate();
  if (path_pub_) path_pub_->on_deactivate();
}
void TraversePlannerPlugin::cleanup() {
  std::lock_guard<std::mutex> lock(mutex_);
  param_handle_.reset();
  stats_pub_.reset();
  path_pub_.reset();
  planner_.reset();
}

void TraversePlannerPlugin::publishStats(const sparrow::TraverseRequest& rq, const sparrow::TraverseResponse& r, bool sunlight) {
  if (!stats_pub_ || !stats_pub_->is_activated()) return;
  sparrow_traverse_ros::msg::PlanningStats m;
  m.header.stamp = clock_->now();
  m.header.frame_id = global_frame_;
  m.success = r.ok();
  m.reject_reason = sparrow::toString(r.reject);
  m.message = r.message;
  m.search_status = sparrow::toString(r.search_status);
  m.mode = (rq.mode == Mode::Safest) ? "safest" : "fastest";
  m.sunlight = sunlight;
  m.expanded = static_cast<uint32_t>(r.expanded);
  m.generated = static_cast<uint32_t>(r.generated);
  m.nodes_used = static_cast<uint32_t>(r.nodes_used);
  m.search_ms = r.planning_ms;
  m.total_ms = r.total_ms;
  m.cost = r.cost;
  m.length_m = r.length_m;
  m.battery_at_goal_wh = r.battery_at_goal_wh;
  m.corners = static_cast<uint32_t>(r.corners);
  m.curvature_violations = static_cast<uint32_t>(r.curvature_violations);
  m.max_curvature = r.max_curvature;
  m.max_slope_deg = r.max_slope_deg;
  m.path_samples = static_cast<uint32_t>(r.path.size());
  stats_pub_->publish(m);
}

nav_msgs::msg::Path TraversePlannerPlugin::createPlan(const geometry_msgs::msg::PoseStamped& start,
                                                      const geometry_msgs::msg::PoseStamped& goal,
                                                      std::function<bool()> /*cancel_checker*/) {
  return createPlan(start, goal);
}

nav_msgs::msg::Path TraversePlannerPlugin::createPlan(const geometry_msgs::msg::PoseStamped& start,
                                                      const geometry_msgs::msg::PoseStamped& goal) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!planner_) throw std::runtime_error("sparrow_traverse: planner is not configured");
  // Goals are local ENU metres in the map frame (REP-105). No silent frame conversion.
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_)
    throw std::runtime_error("sparrow_traverse: reject=wrong_frame: start and goal must be in '" + global_frame_ + "'");

  sparrow::TraverseRequest rq;
  rq.start_x = start.pose.position.x;
  rq.start_y = start.pose.position.y;
  rq.goal_x = goal.pose.position.x;
  rq.goal_y = goal.pose.position.y;
  rq.mode = mode_;
  rq.sunlight_only = sunlight_only_;
  rq.battery_wh = battery_wh_;
  const sparrow::TraverseResponse r = planner_->plan(rq);

  const bool sunlight = sunlight_only_ || planner_->settings().fastest.sun.enabled;
  publishStats(rq, r, sunlight);

  RCLCPP_INFO(logger_, "plan %s: expanded %zu, search %.1f ms, total %.1f ms, %zu samples, %.1f m", sparrow::toString(r.reject),
              r.expanded, r.planning_ms, r.total_ms, r.path.size(), r.length_m);
  if (!r.ok()) {
    throw std::runtime_error(std::string("sparrow_traverse: reject=") + sparrow::toString(r.reject) + ": " + r.message);
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = clock_->now();
  path.poses.reserve(r.path.size());
  for (std::size_t i = 0; i < r.path.size(); ++i) {
    geometry_msgs::msg::PoseStamped p;
    p.header = path.header;
    p.pose.position.x = r.path[i].x;
    p.pose.position.y = r.path[i].y;
    p.pose.position.z = 0.0;
    if (i + 1 < r.path.size()) {
      const double yaw = std::atan2(r.path[i + 1].y - r.path[i].y, r.path[i + 1].x - r.path[i].x);
      p.pose.orientation.z = std::sin(0.5 * yaw);
      p.pose.orientation.w = std::cos(0.5 * yaw);
    } else {
      p.pose.orientation = goal.pose.orientation;
    }
    path.poses.push_back(p);
  }
  if (path_pub_ && path_pub_->is_activated()) path_pub_->publish(path);
  return path;
}

}  // namespace sparrow_traverse_ros

PLUGINLIB_EXPORT_CLASS(sparrow_traverse_ros::TraversePlannerPlugin, nav2_core::GlobalPlanner)
