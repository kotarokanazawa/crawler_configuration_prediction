

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <tf2/LinearMath/Quaternion.h>

#include <mutex>
#include <queue>
#include <unordered_map>
#include <vector>
#include <string>
#include <cmath>
#include <limits>
#include <algorithm>
#include <sstream>
#include <cstdlib>
#include <set>
#include <array>
#include <atomic>
#include <iomanip>
#include <ctime>
#include <fstream>
#include <condition_variable>
#include <chrono>
#include <cstdint>
#include <functional>
#include <thread>

#define LOGI(fmt, ...) RCLCPP_INFO(this->get_logger(), fmt, ##__VA_ARGS__)
#define LOGW(fmt, ...) RCLCPP_WARN(this->get_logger(), fmt, ##__VA_ARGS__)
#define LOGE(fmt, ...) RCLCPP_ERROR(this->get_logger(), fmt, ##__VA_ARGS__)

static inline double wrapPi(double a){
  while (a >  M_PI) a -= 2.0*M_PI;
  while (a < -M_PI) a += 2.0*M_PI;
  return a;
}

static inline double yawFromQuat(const geometry_msgs::msg::Quaternion& q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return wrapPi(std::atan2(siny_cosp, cosy_cosp));
}

static inline int wrapDeg180(int d){
  while (d >= 180) d -= 360;
  while (d < -180) d += 360;
  return d;
}


static inline int foldDeg180(int d){
  d = wrapDeg180(d);
  if (d >=  90) d -= 180;
  if (d <  -90) d += 180;
  return d; 
}


static bool parseBaseAndDeg(const std::string& name, std::string& base, int& deg)
{
  base.clear();
  deg = 0;

  const auto pos = name.rfind('_');
  if (pos == std::string::npos) return false;
  if (pos == 0 || pos + 1 >= name.size()) return false;

  const std::string tail = name.substr(pos + 1);
  char* endp = nullptr;
  const long v = std::strtol(tail.c_str(), &endp, 10);
  if (endp == nullptr || *endp != '\0') return false;

  base = name.substr(0, pos);
  deg  = (int)v;
  return true;
}

[[maybe_unused]] std::string generateCsvFilename(const std::string& node_name_value)
{
  std::string node_name = node_name_value;
  std::replace(node_name.begin(), node_name.end(), '/', '_');

  std::time_t t = std::time(nullptr);
  std::tm* tm = std::localtime(&t);

  std::ostringstream oss;
  oss << node_name << "_"
      << std::put_time(tm, "%Y%m%d_%H%M%S")
      << ".csv";

  return oss.str();
}


static bool parseBaseAndDegAllowCostPrefix(const std::string& name,
                                           std::string& base_out,
                                           int& deg_out)
{
  std::string base;
  int deg=0;
  if (!parseBaseAndDeg(name, base, deg)) return false;

  if (base.rfind("cost_", 0) == 0) base = base.substr(5);

  base_out = base;
  deg_out = deg;
  return true;
}

struct Pose2D {
  double x{0}, y{0}, yaw{0};
};

struct CostBreakdown
{
  double pitch{0.0};
  double roll{0.0};
  double z_contact{0.0};
  double contact_ratio{0.0};
  double flipper{0.0};

  double weightedSum() const
  {
    return pitch + roll + z_contact + contact_ratio + flipper;
  }

  CostBreakdown& operator+=(const CostBreakdown& o)
  {
    pitch         += o.pitch;
    roll          += o.roll;
    z_contact     += o.z_contact;
    contact_ratio += o.contact_ratio;
    flipper       += o.flipper;
    return *this;
  }

  CostBreakdown operator*(double s) const
  {
    CostBreakdown out;
    out.pitch         = pitch * s;
    out.roll          = roll * s;
    out.z_contact     = z_contact * s;
    out.contact_ratio = contact_ratio * s;
    out.flipper       = flipper * s;
    return out;
  }
};

struct CostCache
{
  int rows{0};
  int cols{0};
  std::vector<int> degs;
  std::vector<std::vector<double>> total_cost_by_deg;

  bool ready() const
  {
    return rows > 0 && cols > 0 && !degs.empty() && total_cost_by_deg.size() == degs.size();
  }

  int linear(const grid_map::Index& idx) const
  {
    return static_cast<int>(idx(0)) * cols + static_cast<int>(idx(1));
  }
};

class GridMapLatticeAStarNode : public rclcpp::Node
{
public:
	  GridMapLatticeAStarNode()
	  : rclcpp::Node("gridmap_lattice_astar")
	  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/grid_map_costmaps");
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/move_base_simple/goal");
    alternate_goal_topic_ = declare_parameter<std::string>("alternate_goal_topic", "/goal_pose");
    start_topic_ = declare_parameter<std::string>("start_topic", "");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    use_odom_start_ = declare_parameter<bool>("use_odom_start", true);
    replan_on_map_update_ = declare_parameter<bool>("replan_on_map_update", true);
    freeze_path_on_goal_ = declare_parameter<bool>("freeze_path_on_goal", false);
    mode_topic_ = declare_parameter<std::string>(
      "mode_topic", "/incremental_navigation/mode");

    start_.x = declare_parameter<double>("start.x", 0.0);
    start_.y = declare_parameter<double>("start.y", 0.0);
    start_.yaw = declare_parameter<double>("start.yaw", 0.0);
    goal_.x = declare_parameter<double>("goal.x", 0.0);
    goal_.y = declare_parameter<double>("goal.y", 0.0);
    goal_.yaw = declare_parameter<double>("goal.yaw", 0.0);
    has_goal_ = declare_parameter<bool>("use_parameter_goal", false);

    elevation_layer_ = declare_parameter<std::string>("elevation_layer", "elevation_in");
    z_contact_base_ = declare_parameter<std::string>("z_contact_base", "z_contact");

    zdiff_max_ = declare_parameter<double>("zdiff_max", 0.20);
    edge_sample_ = declare_parameter<double>("edge_sample", 0.10);

    max_pitch_angle_deg_ = declare_parameter<double>("max_pitch_angle_deg", 50.0);
    max_roll_angle_deg_ = declare_parameter<double>("max_roll_angle_deg", 30.0);
    max_body_height_ = declare_parameter<double>("max_body_height", 1.0);
    allow_unknown_traversal_ = declare_parameter<bool>("allow_unknown_traversal", true);
    unknown_cell_cost_ = declare_parameter<double>("unknown_cell_cost", 25.0);
    best_effort_path_ = declare_parameter<bool>("best_effort_path", true);
    enforce_attitude_limits_ = declare_parameter<bool>("enforce_attitude_limits", false);
    enforce_body_height_limit_ = declare_parameter<bool>("enforce_body_height_limit", false);
    enforce_edge_zdiff_ = declare_parameter<bool>("enforce_edge_zdiff", false);

    w_pitch_ = declare_parameter<double>("weights.pitch", 1.0);
    w_roll_ = declare_parameter<double>("weights.roll", 1.0);
    w_z_contact_ = declare_parameter<double>("weights.z_contact", 1.0);
    w_contact_ratio_ = declare_parameter<double>("weights.contact_ratio", 1.0);
    w_flipper_ = declare_parameter<double>("weights.flipper", 1.0);

    hy_iter_max_ = declare_parameter<int>("lattice.iter_max", 400000);
    hy_log_every_ = declare_parameter<int>("lattice.log_every", 20000);
    hy_step_ = declare_parameter<double>("lattice.step", 0.25);
    hy_dyaw_ = declare_parameter<double>("lattice.dyaw", 0.174533);
    hy_yaw_bins_ = declare_parameter<int>("lattice.yaw_bins", 72);
    hy_w_rot_ = declare_parameter<double>("lattice.w_rot", 2.0);
    hy_h_weight_ = declare_parameter<double>("lattice.h_weight", 1.0);
    hy_goal_xy_tol_ = declare_parameter<double>("lattice.goal_xy_tol", 0.30);
    hy_goal_yaw_tol_ = declare_parameter<double>("lattice.goal_yaw_tol", 0.35);
    path_interpolation_step_ =
      std::max(0.0, declare_parameter<double>("path_interpolation_step", 0.05));

    viz_enable_ = declare_parameter<bool>("viz.enable", false);
    viz_every_ = declare_parameter<int>("viz.every", 2000);
    viz_z_ = declare_parameter<double>("viz.z", 0.05);
    viz_scale_ = declare_parameter<double>("viz.scale", 0.03);
    viz_alpha_ = declare_parameter<double>("viz.alpha", 0.8);

    auto latched = rclcpp::QoS(1).reliable().transient_local();
    sub_map_ = create_subscription<grid_map_msgs::msg::GridMap>(
      input_topic_, latched, std::bind(&GridMapLatticeAStarNode::onMap, this, std::placeholders::_1));
    sub_goal_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, 10, std::bind(&GridMapLatticeAStarNode::onGoal, this, std::placeholders::_1));
    if (!alternate_goal_topic_.empty() && alternate_goal_topic_ != goal_topic_) {
      sub_goal_alt_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        alternate_goal_topic_, 10,
        std::bind(&GridMapLatticeAStarNode::onGoal, this, std::placeholders::_1));
    }
    if (!start_topic_.empty()) {
      sub_start_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        start_topic_, 10, std::bind(&GridMapLatticeAStarNode::onStart, this, std::placeholders::_1));
    }
    sub_initial_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        auto start = std::make_shared<geometry_msgs::msg::PoseStamped>();
        start->header = msg->header;
        start->pose = msg->pose.pose;
        onStart(start);
      });
    if (use_odom_start_) {
      sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, 10,
        std::bind(&GridMapLatticeAStarNode::onOdom, this, std::placeholders::_1));
    }
    sub_mode_ = create_subscription<std_msgs::msg::String>(
      mode_topic_, rclcpp::QoS(10).reliable(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data != "global") return;
        {
          std::lock_guard<std::mutex> lk(mtx_);
          if (global_mode_frozen_) return;
          global_mode_frozen_ = true;
          global_goal_pending_ = false;
          ++plan_request_seq_;
        }
        plan_cv_.notify_one();
        LOGI("switched to global mode; current path is frozen");
      });

    pub_path_ = create_publisher<nav_msgs::msg::Path>("~/path_lattice_astar", latched);
    pub_metrics_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "~/planning_metrics", latched);
    pub_statistics_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "~/path_statistics", latched);
    pub_viz_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/viz_lattice", latched);
    status_timer_ = create_wall_timer(
      std::chrono::seconds(2), std::bind(&GridMapLatticeAStarNode::publishStatus_, this));
    parameter_callback_ = add_on_set_parameters_callback(
      std::bind(&GridMapLatticeAStarNode::onParameters, this, std::placeholders::_1));

	    planner_thread_ = std::thread(&GridMapLatticeAStarNode::plannerWorker_, this);
	  }

	  ~GridMapLatticeAStarNode()
	  {
	    {
	      std::lock_guard<std::mutex> lk(mtx_);
	      shutdown_requested_ = true;
	      plan_request_seq_++;
	    }
	    plan_cv_.notify_one();
	    if (planner_thread_.joinable()) planner_thread_.join();
	  }

private:
	  rcl_interfaces::msg::SetParametersResult onParameters(
	    const std::vector<rclcpp::Parameter>& parameters)
	  {
	    rcl_interfaces::msg::SetParametersResult result;
	    result.successful = true;
	    bool weights_changed = false;
	    for (const auto& parameter : parameters) {
	      const std::string& name = parameter.get_name();
	      if (name != "weights.pitch" && name != "weights.roll" &&
	          name != "weights.z_contact" && name != "weights.contact_ratio" &&
	          name != "weights.flipper" && name != "lattice.w_rot" &&
	          name != "lattice.h_weight") {
	        continue;
	      }
	      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
	          !std::isfinite(parameter.as_double()) || parameter.as_double() < 0.0) {
	        result.successful = false;
	        result.reason = name + " must be a finite non-negative double";
	        return result;
	      }
	      const double value = parameter.as_double();
	      if (name == "weights.pitch") w_pitch_ = value;
	      else if (name == "weights.roll") w_roll_ = value;
	      else if (name == "weights.z_contact") w_z_contact_ = value;
	      else if (name == "weights.contact_ratio") w_contact_ratio_ = value;
	      else if (name == "weights.flipper") w_flipper_ = value;
	      else if (name == "lattice.w_rot") hy_w_rot_ = value;
	      else if (name == "lattice.h_weight") hy_h_weight_ = value;
	      weights_changed = true;
	    }

	    if (weights_changed) {
	      {
	        std::lock_guard<std::mutex> lock(mtx_);
	        if (global_mode_frozen_ || (freeze_path_on_goal_ && has_goal_)) {
          RCLCPP_DEBUG(get_logger(),
                       "planner is frozen after goal; ignoring weight update");
	          return result;
	        }
	        latest_plan_reason_ = "weight_update";
	        ++plan_request_seq_;
	      }
	      plan_cv_.notify_one();
	      RCLCPP_DEBUG(get_logger(), "planner weights updated; replanning requested");
	    }
	    return result;
	  }

	  void onMap(const grid_map_msgs::msg::GridMap::SharedPtr msg)
	  {
	    grid_map::GridMap m;
	    grid_map::GridMapRosConverter::fromMessage(*msg, m);
    bool notify_plan = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (global_mode_frozen_ || (freeze_path_on_goal_ && has_goal_)) {
        RCLCPP_DEBUG_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "path is frozen after goal; ignoring costmap update");
        return;
      }
      const bool request_plan = !has_map_ || replan_on_map_update_;
      map_ = std::move(m);
      has_map_ = true;
      if (request_plan) {
        latest_plan_reason_ = "map_update";
        plan_request_seq_++;
        notify_plan = true;
      }
    }
    if (notify_plan) plan_cv_.notify_one();
	  }

  void onStart(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    Pose2D s;
    s.x = msg->pose.position.x;
    s.y = msg->pose.position.y;

    const auto& q = msg->pose.orientation;
    const double siny_cosp = 2.0 * (q.w*q.z + q.x*q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y*q.y + q.z*q.z);
    s.yaw = wrapPi(std::atan2(siny_cosp, cosy_cosp));

    {
	      std::lock_guard<std::mutex> lk(mtx_);
	      if (global_mode_frozen_ || (freeze_path_on_goal_ && has_goal_)) {
	        RCLCPP_DEBUG(get_logger(),
	                     "planner is frozen after goal; ignoring start update");
	        return;
	      }
	      start_ = s;
	      has_current_start_ = true;
	      latest_plan_reason_ = "start_update";
      plan_request_seq_++;
    }
    plan_cv_.notify_one();
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    Pose2D current;
    current.x = msg->pose.pose.position.x;
    current.y = msg->pose.pose.position.y;
    const auto& q = msg->pose.pose.orientation;
    const double siny_cosp = 2.0 * (q.w*q.z + q.x*q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y*q.y + q.z*q.z);
    current.yaw = wrapPi(std::atan2(siny_cosp, cosy_cosp));

    
    
    bool first_current_pose = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      first_current_pose = !has_current_start_;
      start_ = current;
      has_current_start_ = true;
    }
    if (first_current_pose) plan_cv_.notify_one();
  }

	  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
	  {
    Pose2D g;
    g.x = msg->pose.position.x;
    g.y = msg->pose.position.y;

    const auto& q = msg->pose.orientation;
    const double siny_cosp = 2.0 * (q.w*q.z + q.x*q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y*q.y + q.z*q.z);
    g.yaw = wrapPi(std::atan2(siny_cosp, cosy_cosp));

	    {
	      std::lock_guard<std::mutex> lk(mtx_);
	      goal_ = g;
	      has_goal_ = true;
	      if (global_mode_frozen_) global_goal_pending_ = true;
	      latest_plan_reason_ = "goal_update";
	      plan_request_seq_++;
	    }
	    plan_cv_.notify_one();
	  }

  void publishStatus_()
  {
    bool has_map = false;
    bool has_goal = false;
    bool has_start = false;
    uint64_t seq = 0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      has_map = has_map_;
      has_goal = has_goal_;
      has_start = !use_odom_start_ || has_current_start_;
      seq = plan_request_seq_;
    }
    if (!has_map || !has_goal || !has_start) {
      RCLCPP_DEBUG_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "waiting to plan: costmap=%s goal=%s start=%s seq=%lu",
        has_map ? "ok" : "missing",
        has_goal ? "ok" : "missing",
        has_start ? "ok" : "missing",
        static_cast<unsigned long>(seq));
    }
  }

  bool getIndex_(const grid_map::GridMap& m, double x, double y, grid_map::Index& idx) const
  {
    grid_map::Position p(x,y);
    if (!m.isInside(p)) return false;
    return m.getIndex(p, idx);
  }

  bool getFinite_(const grid_map::GridMap& m, const std::string& layer,
                  const grid_map::Index& idx, double& v) const
  {
    if (!m.exists(layer)) return false;
    const float f = m.at(layer, idx);
    if (!std::isfinite(f)) return false;
    v = (double)f;
    return true;
  }

  static inline double degToRad_(double deg){ return deg * M_PI / 180.0; }
  static inline double pow2_(double x){ return x*x; }

  double costPitch_(double v) const        { return std::fabs(v / degToRad_(max_pitch_angle_deg_)); }
  double costRoll_(double v) const         { return std::fabs(v / degToRad_(max_roll_angle_deg_)); }
  double costZContact_(double v) const     { return std::fabs(v / max_body_height_); }
  double costContactRatio_(double v) const { return pow2_(1.0 - std::clamp(v, 0.0, 1.0)); }
  double costFlipper_(double v) const      { return std::fabs(v / degToRad_(90.0)); }

  double costByBase_(const std::string& base, double raw) const
  {
    if      (base == "pitch")         return costPitch_(raw);
    else if (base == "roll")          return costRoll_(raw);
    else if (base == "z_contact")     return costZContact_(raw);
    else if (base == "contact_ratio") return costContactRatio_(raw);
    else if (base == "flipper_fl")    return costFlipper_(raw);
    else if (base == "flipper_fr")    return costFlipper_(raw);
    else if (base == "flipper_bl")    return costFlipper_(raw);
    else if (base == "flipper_br")    return costFlipper_(raw);
    return std::numeric_limits<double>::quiet_NaN();
  }

  bool getRawBaseDeg_(const grid_map::GridMap& m,
                      const std::string& base,
                      int deg,
                      const grid_map::Index& idx,
                      double& out_raw) const
  {
    {
      const std::string ln = base + "_" + std::to_string(deg);
      if (m.exists(ln)) {
        double v=0.0;
        if (getFinite_(m, ln, idx, v)) { out_raw = v; return true; }
      }
    }
    {
      const std::string ln = "cost_" + base + "_" + std::to_string(deg);
      if (m.exists(ln)) {
        double v=0.0;
        if (getFinite_(m, ln, idx, v)) { out_raw = v; return true; }
      }
    }
    return false;
  }

  bool updateDegsFromRawLayers_(const grid_map::GridMap& m)
  {
    std::set<int> degs;

    const std::vector<std::string> bases = {
      "pitch","roll","z_contact","contact_ratio",
      "flipper_fl","flipper_fr","flipper_bl","flipper_br"
    };

    auto isTargetBase = [&](const std::string& b)->bool{
      return std::find(bases.begin(), bases.end(), b) != bases.end();
    };

    for (const auto& ln : m.getLayers()) {
      if (ln == elevation_layer_) continue;

      std::string base;
      int deg=0;
      if (!parseBaseAndDegAllowCostPrefix(ln, base, deg)) continue;
      if (!isTargetBase(base)) continue;

      degs.insert(deg);
    }

    cost_degs_.assign(degs.begin(), degs.end());
    return !cost_degs_.empty();
  }

  int yawToCostDeg_(double yaw) const
  {
    int d = (int)std::lround(wrapPi(yaw) * 180.0 / M_PI);
    d = wrapDeg180(d);
    d = foldDeg180(d);

    if (cost_degs_.empty()) return d;

    int best = cost_degs_.front();
    int best_abs = std::abs(foldDeg180(best) - d);

    for (int v : cost_degs_) {
      const int fv = foldDeg180(v);
      const int a = std::abs(fv - d);
      if (a < best_abs) { best_abs = a; best = v; }
    }
    return best;
  }

	  bool cellCostBreakdownDeg_(const grid_map::GridMap& m,
	                             const grid_map::Index& idx,
	                             int deg,
	                             CostBreakdown& bd) const
	  {
	    bd = CostBreakdown{};

	    double pitch_raw=0.0, roll_raw=0.0;
	    const bool have_pitch = getRawBaseDeg_(m, "pitch", deg, idx, pitch_raw);
	    const bool have_roll = getRawBaseDeg_(m, "roll", deg, idx, roll_raw);
	    if (!have_pitch || !have_roll) {
	      if (!allow_unknown_traversal_) return false;
	      bd.pitch = unknown_cell_cost_;
	      return true;
	    }

    const double pitch_c = costByBase_("pitch", pitch_raw);
    const double roll_c  = costByBase_("roll",  roll_raw);
    if (!std::isfinite(pitch_c) || !std::isfinite(roll_c)) {
      if (!allow_unknown_traversal_) return false;
      bd.pitch = unknown_cell_cost_;
      return true;
    }

    if (enforce_attitude_limits_ && (pitch_c > 1.0 || roll_c > 1.0)) return false;

    if (enforce_body_height_limit_) {
      double z_contact_raw = 0.0;
      if (!getRawBaseDeg_(m, "z_contact", deg, idx, z_contact_raw)) {
        if (!allow_unknown_traversal_) return false;
      } else if (std::fabs(z_contact_raw) > max_body_height_) {
        return false;
      }
    }

    if (std::isfinite(w_pitch_) && w_pitch_ != 0.0) {
      bd.pitch = w_pitch_ * pitch_c;
    }
    if (std::isfinite(w_roll_) && w_roll_ != 0.0) {
      bd.roll = w_roll_ * roll_c;
    }

    if (std::isfinite(w_z_contact_) && w_z_contact_ != 0.0) {
      double raw=0.0;
      if (!getRawBaseDeg_(m, "z_contact", deg, idx, raw)) {
        if (!allow_unknown_traversal_) return false;
        bd.z_contact = unknown_cell_cost_;
      } else {
      const double c = costByBase_("z_contact", raw);
      if (!std::isfinite(c)) {
        if (!allow_unknown_traversal_) return false;
        bd.z_contact = unknown_cell_cost_;
      } else {
      bd.z_contact = w_z_contact_ * c;
      }
      }
    }

    if (std::isfinite(w_contact_ratio_) && w_contact_ratio_ != 0.0) {
      double raw=0.0;
      if (!getRawBaseDeg_(m, "contact_ratio", deg, idx, raw)) {
        if (!allow_unknown_traversal_) return false;
        bd.contact_ratio = unknown_cell_cost_;
      } else {
      const double c = costByBase_("contact_ratio", raw);
      if (!std::isfinite(c)) {
        if (!allow_unknown_traversal_) return false;
        bd.contact_ratio = unknown_cell_cost_;
      } else {
      bd.contact_ratio = w_contact_ratio_ * c;
      }
      }
    }

    if (std::isfinite(w_flipper_) && w_flipper_ != 0.0) {
      double fl_sum = 0.0;
      int fl_cnt = 0;
      const std::array<std::string,4> flb = {"flipper_fl","flipper_fr","flipper_bl","flipper_br"};
      for (const auto& b : flb) {
        double raw=0.0;
        if (!getRawBaseDeg_(m, b, deg, idx, raw)) {
          if (!allow_unknown_traversal_) return false;
          fl_sum += unknown_cell_cost_;
          fl_cnt += 1;
          continue;
        }
        const double c = costByBase_(b, raw);
        if (!std::isfinite(c)) {
          if (!allow_unknown_traversal_) return false;
          fl_sum += unknown_cell_cost_;
          fl_cnt += 1;
          continue;
        }
        fl_sum += c;
        fl_cnt += 1;
      }
      if (fl_cnt != 4) return false;

      const double fl_ave = fl_sum / 4.0;
      bd.flipper = w_flipper_ * fl_ave;
    }

	    return true;
	  }

	  bool cellCostBreakdownYaw_(const grid_map::GridMap& m,
	                             const grid_map::Index& idx,
	                             double yaw_for_cost,
	                             CostBreakdown& bd) const
	  {
	    if (cost_degs_.empty()) return false;
	    return cellCostBreakdownDeg_(m, idx, yawToCostDeg_(yaw_for_cost), bd);
	  }

	  double cellCostYaw_(const grid_map::GridMap& m,
	                      const grid_map::Index& idx,
	                      double yaw_for_cost) const
	  {
	    CostBreakdown bd;
    if (!cellCostBreakdownYaw_(m, idx, yaw_for_cost, bd)) {
      return std::numeric_limits<double>::infinity();
	    }
	    return 1.0 + bd.weightedSum();
	  }

	  int yawToCacheDegIndex_(double yaw, const CostCache& cache) const
	  {
	    int d = static_cast<int>(std::lround(wrapPi(yaw) * 180.0 / M_PI));
	    d = foldDeg180(wrapDeg180(d));

	    int best_i = 0;
	    int best_abs = std::abs(foldDeg180(cache.degs.front()) - d);
	    for (int i = 1; i < static_cast<int>(cache.degs.size()); ++i) {
	      const int a = std::abs(foldDeg180(cache.degs[i]) - d);
	      if (a < best_abs) {
	        best_abs = a;
	        best_i = i;
	      }
	    }
	    return best_i;
	  }

	  bool buildCostCache_(const grid_map::GridMap& m,
	                       CostCache& cache,
	                       const std::function<bool()>& canceled) const
	  {
	    cache = CostCache{};
	    if (cost_degs_.empty()) return false;

	    const auto size = m.getSize();
	    cache.rows = static_cast<int>(size(0));
	    cache.cols = static_cast<int>(size(1));
	    if (cache.rows <= 0 || cache.cols <= 0) return false;

	    cache.degs = cost_degs_;
	    const int cells = cache.rows * cache.cols;
		    cache.total_cost_by_deg.assign(
		        cache.degs.size(),
		        std::vector<double>(cells, std::numeric_limits<double>::quiet_NaN()));

		    if (canceled()) return false;

	    return cache.ready();
	  }

		  double cachedCellCostYaw_(const grid_map::GridMap& m,
		                            CostCache& cache,
	                            const grid_map::Index& idx,
	                            double yaw_for_cost) const
	  {
	    if (!cache.ready()) return cellCostYaw_(m, idx, yaw_for_cost);

	    const int i = static_cast<int>(idx(0));
	    const int j = static_cast<int>(idx(1));
	    if (i < 0 || i >= cache.rows || j < 0 || j >= cache.cols) {
	      return std::numeric_limits<double>::infinity();
	    }

		    const int di = yawToCacheDegIndex_(yaw_for_cost, cache);
		    double& cached = cache.total_cost_by_deg[di][cache.linear(idx)];
		    if (std::isnan(cached)) {
		      CostBreakdown bd;
		      cached = cellCostBreakdownDeg_(m, idx, cache.degs[di], bd)
		          ? 1.0 + bd.weightedSum()
		          : std::numeric_limits<double>::infinity();
		    }
		    return cached;
	  }

  double zAtYaw_(const grid_map::GridMap& m,
                 double x, double y,
                 double yaw_for_z) const
  {
    grid_map::Index idx;
    if (!getIndex_(m, x, y, idx)) return 0.0;
    if (cost_degs_.empty()) return 0.0;

    const int deg = yawToCostDeg_(yaw_for_z);

    double z_contact = 0.0;

    {
      const std::string ln = z_contact_base_ + "_" + std::to_string(deg);
      if (m.exists(ln)) {
        double v=0.0;
        if (getFinite_(m, ln, idx, v)) z_contact = v;
      }
    }

    {
      const std::string ln = "cost_" + z_contact_base_ + "_" + std::to_string(deg);
      if (z_contact == 0.0 && m.exists(ln)) {
        double v=0.0;
        if (getFinite_(m, ln, idx, v)) z_contact = v;
      }
    }

    double elevation = 0.0;
    if (m.exists(elevation_layer_)) {
      double v=0.0;
      if (getFinite_(m, elevation_layer_, idx, v)) elevation = v;
    }

    return elevation + z_contact;
  }

  bool edgeZValid_(const grid_map::GridMap& m,
                   double ax, double ay, double bx, double by,
                   double step) const
  {
    if (!m.exists(elevation_layer_)) return true;

    const double dx = bx-ax;
    const double dy = by-ay;
    const double L = std::hypot(dx,dy);
    if (L < 1e-9) return true;

    auto sampleZ = [&](double x, double y, double& z)->bool {
      grid_map::Index idx;
      if (!getIndex_(m, x, y, idx)) return false;
      double v=0.0;
      if (!getFinite_(m, elevation_layer_, idx, v)) return false;
      z = v;
      return true;
    };

    double z0=0.0;
    if (!sampleZ(ax, ay, z0)) return false;

    double zmin=z0, zmax=z0;
    const int n = std::max(1, (int)std::ceil(L / step));
    for (int i=1; i<=n; ++i) {
      const double t = (double)i/(double)n;
      const double x = ax + t*dx;
      const double y = ay + t*dy;
      double z=0.0;
      if (!sampleZ(x,y,z)) return false;
      zmin = std::min(zmin, z);
      zmax = std::max(zmax, z);
    }
    return (zmax - zmin) <= zdiff_max_;
  }

	  double edgeCostYaw_(const grid_map::GridMap& m,
	                      double ax, double ay,
	                      double bx, double by,
	                      double yaw_for_cost,
	                      double step) const
  {
    const double dx = bx-ax;
    const double dy = by-ay;
    const double L = std::hypot(dx,dy);
    if (L < 1e-9) return 0.0;

    const int n = std::max(1, (int)std::ceil(L / step));
    double acc = 0.0;

    for (int i=0; i<=n; ++i) {
      const double t = (double)i/(double)n;
      const double x = ax + t*dx;
      const double y = ay + t*dy;

      grid_map::Index idx;
      if (!getIndex_(m, x, y, idx)) return std::numeric_limits<double>::infinity();
      const double c = cellCostYaw_(m, idx, yaw_for_cost);
      if (!std::isfinite(c)) return std::numeric_limits<double>::infinity();
      acc += c;
    }
	    return (acc / (double)(n+1)) * L;
	  }

		  double edgeCostYawCached_(const grid_map::GridMap& m,
		                            CostCache& cache,
		                            double ax, double ay,
		                            double bx, double by,
		                            double yaw_from,
		                            double yaw_to,
		                            double step) const
	  {
	    const double dx = bx - ax;
	    const double dy = by - ay;
	    const double L = std::hypot(dx, dy);
	    if (L < 1e-9) return 0.0;

	    const int n = std::max(1, static_cast<int>(std::ceil(L / step)));
	    double acc = 0.0;

	    for (int i = 0; i <= n; ++i) {
	      const double t = static_cast<double>(i) / static_cast<double>(n);
		      const double x = ax + t * dx;
		      const double y = ay + t * dy;
		      const double yaw = wrapPi(
		          yaw_from + t * wrapPi(yaw_to - yaw_from));

		      grid_map::Index idx;
		      if (!getIndex_(m, x, y, idx)) return std::numeric_limits<double>::infinity();
		      const double c = cachedCellCostYaw_(m, cache, idx, yaw);
	      if (!std::isfinite(c)) return std::numeric_limits<double>::infinity();
	      acc += c;
	    }
	    return (acc / static_cast<double>(n + 1)) * L;
	  }

  bool edgeCostBreakdownYaw_(const grid_map::GridMap& m,
                             double ax, double ay,
                             double bx, double by,
                             double yaw_for_cost,
                             double step,
                             CostBreakdown& out_bd,
                             double& out_total_cost) const
  {
    out_bd = CostBreakdown{};
    out_total_cost = 0.0;

    const double dx = bx - ax;
    const double dy = by - ay;
    const double L = std::hypot(dx, dy);
    if (L < 1e-9) return true;

    const int n = std::max(1, (int)std::ceil(L / step));

    CostBreakdown acc_bd;
    for (int i=0; i<=n; ++i) {
      const double t = (double)i / (double)n;
      const double x = ax + t * dx;
      const double y = ay + t * dy;

      grid_map::Index idx;
      if (!getIndex_(m, x, y, idx)) return false;

      CostBreakdown bd;
      if (!cellCostBreakdownYaw_(m, idx, yaw_for_cost, bd)) return false;
      acc_bd += bd;
    }

    const double mean_factor = L / (double)(n + 1);
    out_bd = acc_bd * mean_factor;
    out_total_cost = L + out_bd.weightedSum();
    return true;
  }

	  double rotationCostYaw_(const grid_map::GridMap& m,
	                          double x, double y,
	                          double yaw_from,
	                          double yaw_to) const
  {
    grid_map::Index idx;
    if (!getIndex_(m, x, y, idx)) {
      return std::numeric_limits<double>::infinity();
    }

    const double c0 = cellCostYaw_(m, idx, yaw_from);
    const double c1 = cellCostYaw_(m, idx, yaw_to);
    const double cc = 0.5 * (c0 + c1);

    if (!std::isfinite(cc)) {
      return std::numeric_limits<double>::infinity();
    }

	    return cc * hy_step_ * hy_w_rot_;
	  }

		  double rotationCostYawCached_(const grid_map::GridMap& m,
		                                CostCache& cache,
	                                double x, double y,
	                                double yaw_from,
	                                double yaw_to) const
	  {
	    grid_map::Index idx;
	    if (!getIndex_(m, x, y, idx)) {
	      return std::numeric_limits<double>::infinity();
	    }

	    const double c0 = cachedCellCostYaw_(m, cache, idx, yaw_from);
	    const double c1 = cachedCellCostYaw_(m, cache, idx, yaw_to);
	    const double cc = 0.5 * (c0 + c1);
	    if (!std::isfinite(cc)) {
	      return std::numeric_limits<double>::infinity();
	    }

	    return cc * hy_step_ * hy_w_rot_;
	  }

  bool rotationCostBreakdownYaw_(const grid_map::GridMap& m,
                                 double x, double y,
                                 double yaw_from,
                                 double yaw_to,
                                 CostBreakdown& out_bd,
                                 double& out_total_cost) const
  {
    out_bd = CostBreakdown{};
    out_total_cost = 0.0;

    grid_map::Index idx;
    if (!getIndex_(m, x, y, idx)) return false;

    CostBreakdown bd0, bd1;
    if (!cellCostBreakdownYaw_(m, idx, yaw_from, bd0)) return false;
    if (!cellCostBreakdownYaw_(m, idx, yaw_to,   bd1)) return false;

    out_bd.pitch         = 0.5 * (bd0.pitch         + bd1.pitch)         * hy_step_ * hy_w_rot_;
    out_bd.roll          = 0.5 * (bd0.roll          + bd1.roll)          * hy_step_ * hy_w_rot_;
    out_bd.z_contact     = 0.5 * (bd0.z_contact     + bd1.z_contact)     * hy_step_ * hy_w_rot_;
    out_bd.contact_ratio = 0.5 * (bd0.contact_ratio + bd1.contact_ratio) * hy_step_ * hy_w_rot_;
    out_bd.flipper       = 0.5 * (bd0.flipper       + bd1.flipper)       * hy_step_ * hy_w_rot_;

    out_total_cost = hy_step_ * hy_w_rot_ + out_bd.weightedSum();
    return true;
  }

  int yawToBin_(double yaw) const
  {
    yaw = wrapPi(yaw);
    const double u = (yaw + M_PI) / (2.0*M_PI);
    int k = (int)std::floor(u * (double)hy_yaw_bins_);
    if (k < 0) k = 0;
    if (k >= hy_yaw_bins_) k = hy_yaw_bins_ - 1;
    return k;
  }

  struct HKey { int i; int j; int k; };
  struct HKeyHash {
    size_t operator()(const HKey& a) const {
      size_t h = (size_t)a.i * 2654435761u ^ (size_t)a.j * 889523592u;
      return h ^ ((size_t)a.k * 97531u);
    }
  };
  struct HKeyEq {
    bool operator()(const HKey& a, const HKey& b) const {
      return a.i==b.i && a.j==b.j && a.k==b.k;
    }
  };

  struct HRec {
    double g{std::numeric_limits<double>::infinity()};
    double f{std::numeric_limits<double>::infinity()};
    bool closed{false};
    HKey parent{0,0,0};
    bool has_parent{false};
    double x{0}, y{0}, yaw{0};
  };

  struct HPQ {
    HKey k;
    double f;
    double g;
  };
  struct HPQCmp {
    bool operator()(const HPQ& a, const HPQ& b) const { return a.f > b.f; }
  };

		  bool runLatticeAStar_(const grid_map::GridMap& m,
		                        CostCache& cost_cache,
	                        const Pose2D& s, const Pose2D& g,
	                        nav_msgs::msg::Path& out,
	                        double& out_cost,
	                        size_t& out_expanded,
	                        const std::function<bool()>& canceled) const
	  {
    out_expanded = 0;
    auto h = [&](double x,double y)->double {
      return std::hypot(g.x-x, g.y-y);
    };

    grid_map::Index sidx;
    if (!getIndex_(m, s.x, s.y, sidx)) return false;
    if (!m.isInside(grid_map::Position(g.x, g.y))) {
      LOGW("goal is outside costmap; planning best-effort path toward nearest reachable state");
    }

	    if (cost_degs_.empty()) {
	      LOGW("no available deg found from raw layers");
	      return false;
	    }

	    if (!std::isfinite(cachedCellCostYaw_(m, cost_cache, sidx, s.yaw))) return false;

    auto keyFromState = [&](double x,double y,double yaw, HKey& kk)->bool{
      grid_map::Index idx;
      if (!getIndex_(m, x, y, idx)) return false;
      kk.i = (int)idx(0);
      kk.j = (int)idx(1);
      kk.k = yawToBin_(yaw);
      return true;
    };

    std::unordered_map<HKey, HRec, HKeyHash, HKeyEq> rec;
    rec.reserve(300000);

    auto getRec = [&](const HKey& kk)->HRec&{
      auto it = rec.find(kk);
      if (it==rec.end()) return rec.emplace(kk, HRec{}).first->second;
      return it->second;
    };

    std::priority_queue<HPQ, std::vector<HPQ>, HPQCmp> pq;

    HKey k0;
    if (!keyFromState(s.x,s.y,s.yaw,k0)) return false;
    {
      HRec& r0 = getRec(k0);
      r0.x = s.x;
      r0.y = s.y;
      r0.yaw = wrapPi(s.yaw);
      r0.g = 0.0;
      r0.f = r0.g + hy_h_weight_ * h(r0.x,r0.y);
      pq.push(HPQ{k0, r0.f, r0.g});
    }

    struct Prim {
      double ds;
      double dyaw;
      bool in_place;
    };

    const std::vector<Prim> P = {
      { +hy_step_,  0.0,        false},
      { -hy_step_,  0.0,        false},
      { +hy_step_, +hy_dyaw_,   false},
      { +hy_step_, -hy_dyaw_,   false},
      { -hy_step_, +hy_dyaw_,   false},
      { -hy_step_, -hy_dyaw_,   false},
      { 0.0,      +hy_dyaw_,    true},
      { 0.0,      -hy_dyaw_,    true},
    };

    bool found=false;
    HKey hit{0,0,0};
    out_cost = std::numeric_limits<double>::infinity();

    const auto t0 = std::chrono::steady_clock::now();

	    for (int it=0; it<hy_iter_max_ && !pq.empty(); ++it) {
	      if ((it & 0x3ff) == 0 && canceled()) {
	        RCLCPP_DEBUG(get_logger(), "plan canceled at iter=%d", it);
	        return false;
	      }
	      if (hy_log_every_ > 0 && (it % hy_log_every_) == 0) {
	        const double dt = std::chrono::duration<double>(
	          std::chrono::steady_clock::now() - t0).count();
	        RCLCPP_DEBUG(get_logger(), "iter=%d pq=%zu rec=%zu dt=%.3fs",
	                     it, pq.size(), rec.size(), dt);
      }

      HPQ cur = pq.top();
      pq.pop();

      auto itrec = rec.find(cur.k);
      if (itrec==rec.end()) continue;
      HRec& rc = itrec->second;
      if (rc.closed) continue;
      if (cur.g > rc.g + 1e-12) continue;
      rc.closed = true;
      ++out_expanded;

      const double dxy  = std::hypot(g.x-rc.x, g.y-rc.y);
      const double dyaw = std::fabs(wrapPi(g.yaw - rc.yaw));
      if (dxy <= hy_goal_xy_tol_ && dyaw <= hy_goal_yaw_tol_) {
        found=true;
        hit = cur.k;
        out_cost = rc.g;
        break;
      }

      for (const auto& prim : P) {
        double nx=rc.x, ny=rc.y, nyaw=rc.yaw;

        if (prim.in_place) {
          nyaw = wrapPi(rc.yaw + prim.dyaw);
        } else {
          const double yaw2 = wrapPi(rc.yaw + prim.dyaw);
          nx = rc.x + prim.ds * std::cos(yaw2);
          ny = rc.y + prim.ds * std::sin(yaw2);
          nyaw = yaw2;
        }

        HKey nk;
        if (!keyFromState(nx,ny,nyaw,nk)) continue;

	        double ec = 0.0;

	        if (prim.in_place) {
	          ec = rotationCostYawCached_(m, cost_cache, rc.x, rc.y, rc.yaw, nyaw);
	          if (!std::isfinite(ec)) continue;
	        } else {
	          double ec_rot = 0.0;
	          double ec_trans = 0.0;

	          if (std::abs(prim.dyaw) > 1e-9) {
	            ec_rot = rotationCostYawCached_(m, cost_cache, rc.x, rc.y, rc.yaw, nyaw);
	            if (!std::isfinite(ec_rot)) continue;
	          }

	          if (enforce_edge_zdiff_ && !edgeZValid_(m, rc.x, rc.y, nx, ny, edge_sample_)) continue;

		          ec_trans = edgeCostYawCached_(
		              m, cost_cache, rc.x, rc.y, nx, ny,
		              rc.yaw, nyaw, edge_sample_);
	          if (!std::isfinite(ec_trans)) continue;

          ec = ec_rot + ec_trans;
        }

        HRec& rn = getRec(nk);
        if (rn.closed) continue;

        const double ng = rc.g + ec;
        if (ng + 1e-12 < rn.g) {
          rn.g = ng;
          rn.x = nx;
          rn.y = ny;
          rn.yaw = nyaw;
          rn.f = ng + hy_h_weight_ * h(nx,ny);
          rn.parent = cur.k;
          rn.has_parent = true;
          pq.push(HPQ{nk, rn.f, rn.g});
        }
      }

      if (viz_enable_ && viz_every_ > 0 && (it % viz_every_) == 0) {
        publishLatticeViz_(m, rec);
      }
    }

    if (!found) {
      if (!best_effort_path_) return false;
      double best_goal_distance = std::numeric_limits<double>::infinity();
      double best_goal_score = std::numeric_limits<double>::infinity();
      bool have_best = false;
      HKey best_key{0, 0, 0};
      for (const auto& kv : rec) {
        const HRec& r = kv.second;
        if (!std::isfinite(r.g)) continue;
        const double dxy = std::hypot(g.x - r.x, g.y - r.y);
        const double dyaw = std::abs(wrapPi(g.yaw - r.yaw));
        const double score = dxy + 0.1 * dyaw;
        if (!have_best || score < best_goal_score) {
          best_goal_score = score;
          best_goal_distance = dxy;
          best_key = kv.first;
          hit = kv.first;
          out_cost = r.g;
          have_best = true;
        }
      }
      if (!have_best) return false;
      LOGW("goal not reached; publishing best-effort path to nearest state (remaining %.3f m)",
           best_goal_distance);
    }

    if (viz_enable_) {
      publishLatticeViz_(m, rec);
    }

    std::vector<HKey> keys;
    HKey cur = hit;
    for (int guard=0; guard<800000; ++guard) {
      keys.push_back(cur);
      auto itrec = rec.find(cur);
      if (itrec==rec.end()) break;
      if (!itrec->second.has_parent) break;
      cur = itrec->second.parent;
    }
    std::reverse(keys.begin(), keys.end());
    if (keys.empty()) return false;

    out.header.frame_id = m.getFrameId();
    out.header.stamp = now();
    out.poses.clear();
    out.poses.reserve(keys.size() * std::max(1, static_cast<int>(
      std::ceil(std::max(0.0, hy_step_) / std::max(1.0e-6, path_interpolation_step_)))));

    geometry_msgs::msg::PoseStamped previous_pose;
    bool have_previous_pose = false;
    for (const auto& kk : keys) {
      auto itrec = rec.find(kk);
      if (itrec==rec.end()) continue;
      const HRec& r = itrec->second;

      geometry_msgs::msg::PoseStamped ps;
      ps.header = out.header;
      ps.pose.position.x = r.x;
      ps.pose.position.y = r.y;
      ps.pose.position.z = zAtYaw_(m, r.x, r.y, r.yaw) + 0.1;

      tf2::Quaternion q;
      q.setRPY(0,0,r.yaw);
      ps.pose.orientation.x=q.x();
      ps.pose.orientation.y=q.y();
      ps.pose.orientation.z=q.z();
      ps.pose.orientation.w=q.w();

      if (have_previous_pose && path_interpolation_step_ > 1.0e-6) {
        const double x0 = previous_pose.pose.position.x;
        const double y0 = previous_pose.pose.position.y;
        const double z0 = previous_pose.pose.position.z;
        const double yaw0 = yawFromQuat(previous_pose.pose.orientation);
        const double dx = ps.pose.position.x - x0;
        const double dy = ps.pose.position.y - y0;
        const double dz = ps.pose.position.z - z0;
        const double segment_length = std::hypot(dx, dy);
        const int segments = std::max(
          1, static_cast<int>(std::ceil(segment_length / path_interpolation_step_)));
        for (int i = 1; i < segments; ++i) {
          const double ratio = static_cast<double>(i) / static_cast<double>(segments);
          geometry_msgs::msg::PoseStamped interp;
          interp.header = out.header;
          interp.pose.position.x = x0 + ratio * dx;
          interp.pose.position.y = y0 + ratio * dy;
          interp.pose.position.z = z0 + ratio * dz;
          const double yaw = wrapPi(yaw0 + ratio * wrapPi(r.yaw - yaw0));
          tf2::Quaternion iq;
          iq.setRPY(0, 0, yaw);
          interp.pose.orientation.x = iq.x();
          interp.pose.orientation.y = iq.y();
          interp.pose.orientation.z = iq.z();
          interp.pose.orientation.w = iq.w();
          out.poses.push_back(interp);
        }
      }
      out.poses.push_back(ps);
      previous_pose = ps;
      have_previous_pose = true;
    }

    return true;
  }

  bool analyzeFinalPathCosts_(const grid_map::GridMap& m,
                              const nav_msgs::msg::Path& ph,
                              CostBreakdown& total_bd,
                              double& total_cost,
                              double& total_length) const
  {
    total_bd = CostBreakdown{};
    total_cost = 0.0;
    total_length = 0.0;

    if (ph.poses.empty()) return false;
    if (ph.poses.size() == 1) {
      total_cost = 0.0;
      total_length = 0.0;
      return true;
    }

    auto yawFromQuat = [&](const geometry_msgs::msg::Quaternion& q)->double {
      const double siny_cosp = 2.0 * (q.w*q.z + q.x*q.y);
      const double cosy_cosp = 1.0 - 2.0 * (q.y*q.y + q.z*q.z);
      return wrapPi(std::atan2(siny_cosp, cosy_cosp));
    };

    for (size_t i=1; i<ph.poses.size(); ++i) {
      const auto& a = ph.poses[i-1].pose;
      const auto& b = ph.poses[i].pose;

      const double ax = a.position.x;
      const double ay = a.position.y;
      const double bx = b.position.x;
      const double by = b.position.y;

      const double yaw_a = yawFromQuat(a.orientation);
      const double yaw_b = yawFromQuat(b.orientation);

      const double L = std::hypot(bx - ax, by - ay);

      if (std::abs(wrapPi(yaw_b - yaw_a)) > 1e-9) {
        CostBreakdown rot_bd;
        double rot_total = 0.0;
        if (!rotationCostBreakdownYaw_(m, ax, ay, yaw_a, yaw_b, rot_bd, rot_total)) {
          return false;
        }
        total_bd += rot_bd;
        total_cost += rot_total;
      }

      if (L > 1e-9) {
        CostBreakdown seg_bd;
        double seg_total = 0.0;
        if (!edgeCostBreakdownYaw_(m, ax, ay, bx, by, yaw_b, edge_sample_, seg_bd, seg_total)) {
          return false;
        }

        total_bd += seg_bd;
        total_cost += seg_total;
        total_length += L;
      }
    }

    return true;
  }

  bool validateFinalPathConstraints_(const grid_map::GridMap& m,
                                     const nav_msgs::msg::Path& path) const
  {
    for (size_t i = 0; i < path.poses.size(); ++i) {
      const auto& pose = path.poses[i].pose;
      grid_map::Index idx;
      if (!getIndex_(m, pose.position.x, pose.position.y, idx)) {
        LOGW("final path rejected: pose %zu is outside the costmap", i);
        return false;
      }

      CostBreakdown bd;
      if (!cellCostBreakdownYaw_(m, idx, yawFromQuat(pose.orientation), bd)) {
        LOGW("final path rejected: pose %zu violates a terrain constraint", i);
        return false;
      }
    }
    return true;
  }

  static inline std_msgs::msg::ColorRGBA colorRGBA(float r,float g,float b,float a){
    std_msgs::msg::ColorRGBA c;
    c.r=r; c.g=g; c.b=b; c.a=a;
    return c;
  }

  inline void pushDeleteAll_(visualization_msgs::msg::MarkerArray& ma,
                             const std::string& frame_id) const
  {
    visualization_msgs::msg::Marker del;
    del.header.frame_id = frame_id;
    del.header.stamp = now();
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(del);
  }

  void publishLatticeViz_(const grid_map::GridMap& m,
                          const std::unordered_map<HKey, HRec, HKeyHash, HKeyEq>& rec) const
  {
    std::vector<geometry_msgs::msg::Point> open_pts;
    std::vector<geometry_msgs::msg::Point> closed_pts;
    open_pts.reserve(rec.size()/2);
    closed_pts.reserve(rec.size()/2);

    for (const auto& kv : rec) {
      const HRec& r = kv.second;
      if (!std::isfinite(r.g)) continue;

      geometry_msgs::msg::Point p;
      p.x = r.x;
      p.y = r.y;
      p.z = viz_z_;

      if (r.closed) closed_pts.push_back(p);
      else open_pts.push_back(p);
    }

    visualization_msgs::msg::MarkerArray ma;
    pushDeleteAll_(ma, m.getFrameId());

    auto mkPoints = [&](const std::string& ns, int id,
                        const std::vector<geometry_msgs::msg::Point>& pts,
                        const std_msgs::msg::ColorRGBA& col)
    {
      visualization_msgs::msg::Marker mk;
      mk.header.frame_id = m.getFrameId();
      mk.header.stamp = now();
      mk.ns = ns;
      mk.id = id;
      mk.type = visualization_msgs::msg::Marker::POINTS;
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose.orientation.w = 1.0;
      mk.scale.x = viz_scale_;
      mk.scale.y = viz_scale_;
      mk.color = col;
      mk.points = pts;
      ma.markers.push_back(mk);
    };

    const float a = (float)viz_alpha_;
    mkPoints("lattice_closed", 0, closed_pts, colorRGBA(0.9f,0.2f,0.2f,a));
    mkPoints("lattice_open",   1, open_pts,   colorRGBA(1.0f,0.7f,0.2f,a));

    pub_viz_->publish(ma);
  }

	  bool isPlanCanceled_(uint64_t seq) const
	  {
	    std::lock_guard<std::mutex> lk(mtx_);
	    return shutdown_requested_ || seq != plan_request_seq_;
	  }

	  void plannerWorker_()
	  {
	    uint64_t handled_seq = 0;

	    while (rclcpp::ok()) {
	      grid_map::GridMap m;
	      Pose2D s, g;
	      std::string reason;
	      uint64_t seq = 0;

	      {
	        std::unique_lock<std::mutex> lk(mtx_);
	        plan_cv_.wait(lk, [&] {
	          return shutdown_requested_ ||
	                 (has_map_ && has_goal_ &&
	                  (!global_mode_frozen_ || global_goal_pending_) &&
	                  (!use_odom_start_ || has_current_start_) &&
	                  plan_request_seq_ != handled_seq);
	        });

	        if (shutdown_requested_) return;

	        seq = plan_request_seq_;
	        m = map_;
	        s = start_;
	        g = goal_;
	        reason = latest_plan_reason_;
	        if (global_mode_frozen_) global_goal_pending_ = false;
	      }

	      planAndPublish_(reason, seq, m, s, g);
	      handled_seq = seq;
	    }
	  }

	  void planAndPublish_(const std::string& reason,
	                       uint64_t plan_seq,
	                       const grid_map::GridMap& m,
	                       Pose2D s,
	                       Pose2D g)
	  {
	    s.yaw = wrapPi(s.yaw);
	    g.yaw = wrapPi(g.yaw);

	    const bool ok_degs = updateDegsFromRawLayers_(m);
    if (!ok_degs) {
      LOGW("no available deg found from raw layers");
      return;
    }

    {
      const int test_deg = cost_degs_.front();
      const std::string ln0 = z_contact_base_ + "_" + std::to_string(test_deg);
      const std::string ln1 = "cost_" + z_contact_base_ + "_" + std::to_string(test_deg);
      if (!m.exists(ln0) && !m.exists(ln1)) {
        LOGW("missing '%s_<deg>' layers (plan skipped)", z_contact_base_.c_str());
	        return;
	      }
	    }

	    CostCache cost_cache;
	    const auto cache_t0 = std::chrono::steady_clock::now();
	    if (!buildCostCache_(m, cost_cache, [&] { return isPlanCanceled_(plan_seq); })) {
	      if (isPlanCanceled_(plan_seq)) return;
	      LOGW("cost cache build failed");
	      return;
	    }
	    const double cache_dt = std::chrono::duration<double>(
	      std::chrono::steady_clock::now() - cache_t0).count();
	    if (isPlanCanceled_(plan_seq)) return;

	    nav_msgs::msg::Path ph;
	    double best_cost = std::numeric_limits<double>::infinity();
	    size_t expanded_nodes = 0;

    {
      std::ostringstream oss;
      oss << "plan start (" << reason << "): "
          << "s(" << s.x << "," << s.y << "," << s.yaw << ") "
          << "g(" << g.x << "," << g.y << "," << g.yaw << ") "
          << "degs=" << cost_degs_.size()
          << " w=[pitch=" << w_pitch_
          << " roll=" << w_roll_
          << " z=" << w_z_contact_
	          << " cr=" << w_contact_ratio_
	          << " fl=" << w_flipper_
	          << " rot=" << hy_w_rot_
	          << "] cache_dt=" << cache_dt << "s";
	      RCLCPP_DEBUG(get_logger(), "%s", oss.str().c_str());
	    }

	    const auto t0 = std::chrono::steady_clock::now();
	    const bool ok = runLatticeAStar_(m, cost_cache, s, g, ph, best_cost, expanded_nodes,
	                                     [&] { return isPlanCanceled_(plan_seq); });
	    const double dt = std::chrono::duration<double>(
	      std::chrono::steady_clock::now() - t0).count();

	    if (isPlanCanceled_(plan_seq)) return;

	    if (!ok) {
	      publishPlanningMetrics_(false, cache_dt, dt, 0, best_cost, 0.0,
	                              expanded_nodes);
	      LOGW("plan failed dt=%.3fs", dt);
	      return;
	    }

    if (!validateFinalPathConstraints_(m, ph)) {
      publishPlanningMetrics_(false, cache_dt, dt, ph.poses.size(),
                              best_cost, 0.0, expanded_nodes);
      return;
    }

	    pub_path_->publish(ph);

	    if (isPlanCanceled_(plan_seq)) return;

	    CostBreakdown total_bd;
    double total_cost = 0.0;
    double total_length = 0.0;
    const bool analyzed = analyzeFinalPathCosts_(m, ph, total_bd, total_cost, total_length);

    publishPlanningMetrics_(true, cache_dt, dt, ph.poses.size(),
                            best_cost, total_length, expanded_nodes);
    publishPathStatistics_(m, ph, total_length);

    LOGI("plan success: poses=%zu length=%.3f g_cost=%.3f analyzed_total_cost=%.3f expanded=%zu dt=%.3fs",
         ph.poses.size(), total_length, best_cost, total_cost, expanded_nodes, dt);

    if (!analyzed) {
      LOGW("path cost breakdown analysis failed");
      return;
    }

    const double weighted_sum = total_bd.weightedSum();

    auto ratioPct = [&](double v)->double {
      if (weighted_sum <= 1e-12) return 0.0;
      return 100.0 * v / weighted_sum;
    };

    RCLCPP_DEBUG(get_logger(), "path weighted cost sums: pitch=%.6f roll=%.6f z_contact=%.6f contact_ratio=%.6f flipper=%.6f sum=%.6f total_cost=%.6f",
         total_bd.pitch,
         total_bd.roll,
         total_bd.z_contact,
         total_bd.contact_ratio,
         total_bd.flipper,
         weighted_sum,
         total_cost);

    RCLCPP_DEBUG(get_logger(), "path weighted cost ratios [%%]: pitch=%.2f roll=%.2f z_contact=%.2f contact_ratio=%.2f flipper=%.2f",
         ratioPct(total_bd.pitch),
         ratioPct(total_bd.roll),
         ratioPct(total_bd.z_contact),
         ratioPct(total_bd.contact_ratio),
         ratioPct(total_bd.flipper));
  }

  void publishPlanningMetrics_(bool success, double cache_sec,
                               double search_sec, size_t poses,
                               double path_cost, double path_length,
                               size_t expanded_nodes) const
  {
    
    
    
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {success ? 1.0 : 0.0, cache_sec, search_sec,
                cache_sec + search_sec, static_cast<double>(poses),
                path_cost, path_length, static_cast<double>(expanded_nodes)};
    pub_metrics_->publish(msg);
  }

  void publishPathStatistics_(const grid_map::GridMap& m,
                              const nav_msgs::msg::Path& path,
                              double path_length) const
  {
    std::vector<double> pitch, roll, z_contact, contact_ratio;
    std::vector<double> mean_flipper;
    double accum_pitch = 0.0, accum_roll = 0.0, accum_z = 0.0;
    double accum_flipper = 0.0;
    pitch.reserve(path.poses.size());
    roll.reserve(path.poses.size());
    for (const auto& stamped : path.poses) {
      const auto& q = stamped.pose.orientation;
      const double yaw = wrapPi(std::atan2(
        2.0 * (q.w*q.z + q.x*q.y),
        1.0 - 2.0 * (q.y*q.y + q.z*q.z)));
      grid_map::Index idx;
      double p = 0.0, r = 0.0, z = 0.0, contact = 0.0;
      if (!getIndex_(m, stamped.pose.position.x, stamped.pose.position.y, idx)) return;
      const int deg = yawToCostDeg_(yaw);
      if (!getRawBaseDeg_(m, "pitch", deg, idx, p) ||
          !getRawBaseDeg_(m, "roll", deg, idx, r) ||
          !getRawBaseDeg_(m, "z_contact", deg, idx, z) ||
          !getRawBaseDeg_(m, "contact_ratio", deg, idx, contact)) return;
      std::array<double, 4> flipper{};
      const std::array<std::string, 4> flipper_names = {
        "flipper_fl", "flipper_fr", "flipper_bl", "flipper_br"};
      for (size_t i = 0; i < flipper_names.size(); ++i) {
        if (!getRawBaseDeg_(m, flipper_names[i], deg, idx, flipper[i])) return;
      }
      if (!pitch.empty()) {
        accum_pitch += std::fabs(p - pitch.back());
        accum_roll += std::fabs(r - roll.back());
        accum_z += std::fabs(z - z_contact.back());
        double edge_flipper = 0.0;
        
        const auto& previous_pose = path.poses[pitch.size() - 1].pose;
        const auto& pq = previous_pose.orientation;
        const double previous_yaw = wrapPi(std::atan2(
          2.0 * (pq.w*pq.z + pq.x*pq.y),
          1.0 - 2.0 * (pq.y*pq.y + pq.z*pq.z)));
        grid_map::Index previous_idx;
        if (!getIndex_(m, previous_pose.position.x, previous_pose.position.y,
                       previous_idx)) return;
        const int previous_deg = yawToCostDeg_(previous_yaw);
        for (size_t i = 0; i < flipper_names.size(); ++i) {
          double previous = 0.0;
          if (!getRawBaseDeg_(m, flipper_names[i], previous_deg,
                              previous_idx, previous)) return;
          edge_flipper += std::fabs(flipper[i] - previous);
        }
        accum_flipper += edge_flipper / 4.0;
      }
      pitch.push_back(p);
      roll.push_back(r);
      z_contact.push_back(z);
      contact_ratio.push_back(contact);
      mean_flipper.push_back(
        (flipper[0] + flipper[1] + flipper[2] + flipper[3]) / 4.0);
    }
    if (pitch.empty()) return;

    auto stats = [](const std::vector<double>& values) {
      std::array<double, 4> out{{0.0, 0.0, 0.0, 0.0}};
      if (values.empty()) return out;
      out[0] = std::numeric_limits<double>::infinity();
      for (double value : values) {
        out[0] = std::min(out[0], std::fabs(value));
        out[1] = std::max(out[1], std::fabs(value));
        out[2] += value;
      }
      out[2] /= static_cast<double>(values.size());
      if (values.size() > 1) {
        for (double value : values) out[3] += pow2_(value - out[2]);
        out[3] /= static_cast<double>(values.size() - 1);
      }
      return out;
    };
    const auto pitch_stats = stats(pitch);
    const auto roll_stats = stats(roll);
    const auto z_stats = stats(z_contact);
    const auto contact_stats = stats(contact_ratio);
    const auto flipper_stats = stats(mean_flipper);
    
    
    
    
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {static_cast<double>(path.poses.size()), path_length,
                accum_pitch, accum_roll, accum_z, accum_flipper,
                pitch_stats[0], pitch_stats[1], pitch_stats[2], pitch_stats[3],
                roll_stats[0], roll_stats[1], roll_stats[2], roll_stats[3],
                z_stats[0], z_stats[1], z_stats[2], z_stats[3],
                contact_stats[0], contact_stats[1], contact_stats[2], contact_stats[3],
                flipper_stats[0], flipper_stats[1], flipper_stats[2], flipper_stats[3]};
    pub_statistics_->publish(msg);
  }

  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_map_;
	  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_, sub_goal_alt_, sub_start_;
	  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_initial_pose_;
	  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
	  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_metrics_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_statistics_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_viz_;
  rclcpp::TimerBase::SharedPtr status_timer_;

	  mutable std::mutex mtx_;
	  std::condition_variable plan_cv_;
	  std::thread planner_thread_;
	  bool shutdown_requested_{false};
	  uint64_t plan_request_seq_{0};
	  std::string latest_plan_reason_{"initial"};
	  grid_map::GridMap map_;
	  bool has_map_{false};

  Pose2D start_;
  bool has_current_start_{false};
  Pose2D goal_;
  bool has_goal_{false};

  std::string input_topic_;
  std::string goal_topic_;
  std::string alternate_goal_topic_;
  std::string start_topic_;
  std::string odom_topic_;
  bool use_odom_start_{true};
  bool replan_on_map_update_{true};
  bool freeze_path_on_goal_{false};
  std::string mode_topic_{"/incremental_navigation/mode"};
  bool global_mode_frozen_{false};
  bool global_goal_pending_{false};

  std::string elevation_layer_;
  std::string z_contact_base_;

  std::vector<int> cost_degs_;

  double zdiff_max_{0.20};
  double edge_sample_{0.10};

  double max_pitch_angle_deg_{50.0};
  double max_roll_angle_deg_{30.0};
  double max_body_height_{1.0};
  bool allow_unknown_traversal_{true};
  double unknown_cell_cost_{25.0};
  bool best_effort_path_{true};
  bool enforce_attitude_limits_{false};
  bool enforce_body_height_limit_{false};
  bool enforce_edge_zdiff_{false};

  std::atomic<double> w_pitch_{1.0};
  std::atomic<double> w_roll_{1.0};
  std::atomic<double> w_z_contact_{1.0};
  std::atomic<double> w_contact_ratio_{1.0};
  std::atomic<double> w_flipper_{1.0};

  int hy_iter_max_{400000};
  int hy_log_every_{20000};
  double hy_step_{0.25};
  double hy_dyaw_{0.174533};
  int hy_yaw_bins_{72};
  std::atomic<double> hy_w_rot_{2.0};
  std::atomic<double> hy_h_weight_{1.0};
  double hy_goal_xy_tol_{0.30};
  double hy_goal_yaw_tol_{0.35};
  double path_interpolation_step_{0.05};

  bool viz_enable_{false};
  int viz_every_{2000};
  double viz_z_{0.05};
  double viz_scale_{0.03};
  double viz_alpha_{0.8};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GridMapLatticeAStarNode>());
  rclcpp::shutdown();
  return 0;
}
