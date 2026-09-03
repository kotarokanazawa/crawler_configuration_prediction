
#include "Costmap/global_costmap_builder.hpp"

#include <limits>
#include <cmath>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <ctime>
#include <algorithm>
#include <unordered_map>
#include <vector>
#include <chrono>

static std::string makeSlotId(double x, double y, double yaw)
{
  auto q = [](double v, double res)->int {
    return (res > 0.0) ? (int)std::llround(v / res) : (int)std::llround(v);
  };

  const int qx   = q(x,   0.05);
  const int qy   = q(y,   0.05);
  const int qyaw = q(yaw, 5.0 * M_PI / 180.0);

  auto signTag = [](int v)->char { return (v < 0) ? 'm' : 'p'; };
  auto absInt  = [](int v)->int { return (v < 0) ? -v : v; };

  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "x_%c%06d_y_%c%06d_yaw_%c%06d",
                signTag(qx),   absInt(qx),
                signTag(qy),   absInt(qy),
                signTag(qyaw), absInt(qyaw));
  return std::string(buf);
}

static double totalCostFromPatchResult(const PatchResult& r)
{
    constexpr double kPi = 3.14159265358979323846;
    const double flipper_mean =
        (std::abs(r.flipper.fl) + std::abs(r.flipper.fr) +
         std::abs(r.flipper.bl) + std::abs(r.flipper.br)) / 4.0;
    const double contact = std::clamp(r.contact_ratio, 0.0, 1.0);
    return std::abs(r.pitch) / (50.0 * kPi / 180.0) +
           std::abs(r.roll) / (30.0 * kPi / 180.0) +
           10.0 * std::pow(1.0 - contact, 2) +
           10.0 * flipper_mean / (90.0 * kPi / 180.0);
}

static std::string makeTopic(const std::string& prefix, const std::string& slot_id)
{
  return prefix + "/" + slot_id;
}

static inline double yawFromQuat(const geometry_msgs::msg::Quaternion& q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

bool GlobalCostmapBuilder::extractSearchWindow(
    const grid_map::GridMap& in,
    grid_map::GridMap& out) const
{
    if (!use_search_window_) {
        out = in;
        return true;
    }

    const grid_map::Position center(search_center_x_, search_center_y_);
    const grid_map::Length   length(search_length_, search_width_);

    bool success = false;
    out = in.getSubmap(center, length, success);
    if (!success) {
        RCLCPP_WARN(this->get_logger(),
            "[GlobalCostmapBuilder] getSubmap failed. center=(%.2f,%.2f) length=(%.2f,%.2f)",
            search_center_x_, search_center_y_, search_length_, search_width_);
        return false;
    }
    return true;
}

bool GlobalCostmapBuilder::useBaseFrameWindowMode() const
{
    return costmap_update_mode_ == "base_frame_window_accumulate";
}

bool GlobalCostmapBuilder::extractBaseFrameWindow(
    const grid_map::GridMap& in,
    grid_map::GridMap& out) const
{
    nav_msgs::msg::Odometry odom_copy;
    {
        std::lock_guard<std::mutex> lk(odom_mtx_);
        if (!have_odom_) return false;
        odom_copy = odom_;
    }

    const grid_map::Position center(
        odom_copy.pose.pose.position.x,
        odom_copy.pose.pose.position.y);
    
    
    const double yaw = yawFromQuat(odom_copy.pose.pose.orientation);
    const double abs_cos = std::abs(std::cos(yaw));
    const double abs_sin = std::abs(std::sin(yaw));
    const grid_map::Length length(
        abs_cos * base_window_length_ + abs_sin * base_window_width_,
        abs_sin * base_window_length_ + abs_cos * base_window_width_);

    bool success = false;
    out = in.getSubmap(center, length, success);
    if (!success) {
        RCLCPP_WARN(this->get_logger(),
                    "[GlobalCostmapBuilder] base-frame window extraction failed at (%.2f, %.2f).",
                    center.x(), center.y());
        return false;
    }
    return true;
}

bool GlobalCostmapBuilder::isInsideBaseFrameWindow(double x, double y) const
{
    nav_msgs::msg::Odometry odom_copy;
    {
        std::lock_guard<std::mutex> lk(odom_mtx_);
        if (!have_odom_) return false;
        odom_copy = odom_;
    }

    const auto& pose = odom_copy.pose.pose;
    const double yaw = yawFromQuat(pose.orientation);
    const double dx = x - pose.position.x;
    const double dy = y - pose.position.y;
    const double forward = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double lateral = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    return std::abs(forward) <= 0.5 * base_window_length_ &&
           std::abs(lateral) <= 0.5 * base_window_width_;
}

void GlobalCostmapBuilder::mergeAccumulatedCostmap(
    const grid_map::GridMap& update,
    grid_map::GridMap& merged)
{
    if (!has_accumulated_costmap_) {
        accumulated_costmap_ = update;
        has_accumulated_costmap_ = true;
        merged = accumulated_costmap_;
        return;
    }

    const auto old_center = accumulated_costmap_.getPosition();
    const auto old_len = accumulated_costmap_.getLength();
    const auto new_center = update.getPosition();
    const auto new_len = update.getLength();

    const double min_x = std::min(old_center.x() - 0.5 * old_len.x(),
                                  new_center.x() - 0.5 * new_len.x());
    const double max_x = std::max(old_center.x() + 0.5 * old_len.x(),
                                  new_center.x() + 0.5 * new_len.x());
    const double min_y = std::min(old_center.y() - 0.5 * old_len.y(),
                                  new_center.y() - 0.5 * new_len.y());
    const double max_y = std::max(old_center.y() + 0.5 * old_len.y(),
                                  new_center.y() + 0.5 * new_len.y());

    grid_map::GridMap next(update.getLayers());
    next.setFrameId(update.getFrameId());
    next.setGeometry(
        grid_map::Length(max_x - min_x, max_y - min_y),
        xy_step_,
        grid_map::Position(0.5 * (min_x + max_x), 0.5 * (min_y + max_y)));
    next.setTimestamp(update.getTimestamp());

    for (const auto& layer : next.getLayers()) {
        next[layer].setConstant(std::numeric_limits<float>::quiet_NaN());
    }

    auto copyFinite = [](const grid_map::GridMap& src, grid_map::GridMap& dst) {
        for (const auto& layer : src.getLayers()) {
            if (!dst.exists(layer)) continue;
            for (grid_map::GridMapIterator it(src); !it.isPastEnd(); ++it) {
                const float value = src.at(layer, *it);
                if (!std::isfinite(value)) continue;
                grid_map::Position pos;
                if (!src.getPosition(*it, pos)) continue;
                grid_map::Index dst_index;
                if (dst.getIndex(pos, dst_index)) dst.at(layer, dst_index) = value;
            }
        }
    };

    copyFinite(accumulated_costmap_, next);
    copyFinite(update, next);
    accumulated_costmap_ = next;
    merged = accumulated_costmap_;
}

GlobalCostmapBuilder::GlobalCostmapBuilder(const rclcpp::NodeOptions& options)
    : rclcpp::Node("global_costmap_builder", options)
{
    
    input_topic_  = this->declare_parameter<std::string>("input_topic",  "/grid_map");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/global/costmap");
    height_layer_ = this->declare_parameter<std::string>("height_layer", "elevation");
    assume_unknown_as_odom_z0_ =
        this->declare_parameter<bool>("assume_unknown_as_odom_z0", false);
    unknown_assumed_height_ =
        this->declare_parameter<double>("unknown_assumed_height", 0.0);
    elevation_median_filter_enable_ =
        this->declare_parameter<bool>("elevation_median_filter.enable", false);
    elevation_median_filter_window_ =
        this->declare_parameter<int>("elevation_median_filter.window", 3);
    if (elevation_median_filter_window_ < 1 ||
        elevation_median_filter_window_ % 2 == 0) {
      throw std::invalid_argument(
          "elevation_median_filter.window must be a positive odd integer");
    }
    recompute_changed_cells_only_ =
        this->declare_parameter<bool>("recompute_changed_cells_only", false);
    terrain_change_height_epsilon_ =
        this->declare_parameter<double>("terrain_change_height_epsilon", 0.01);
    terrain_change_recompute_padding_ =
        this->declare_parameter<double>("terrain_change_recompute_padding", 0.0);

    xy_step_      = this->declare_parameter<double>("xy_step", 0.20);
    yaw_bins_     = this->declare_parameter<int>("yaw_bins", 1);
    yaw_min_      = this->declare_parameter<double>("yaw_min", -90.0);
    yaw_max_      = this->declare_parameter<double>("yaw_max",  90.0);
    publish_rate_ = this->declare_parameter<double>("publish_rate", 1.0);

    
    this->declare_parameter("out_layer_bases", std::vector<std::string>{
        "pitch","roll","z_contact",
        "flipper_fl","flipper_fr","flipper_bl","flipper_br",
        "contact_ratio","cost_total"
    });
    out_layer_bases_ = this->get_parameter("out_layer_bases").as_string_array();

    
    reference_type_  = this->declare_parameter<int>("reference_type", 0);
    method_body_     = this->declare_parameter<int>("method_body", 0);
    method_flipper_  = this->declare_parameter<int>("method_flipper", 0);
    use_flipper_aware_contact_ratio_ =
      this->declare_parameter<bool>("use_flipper_aware_contact_ratio", false);

    
    geom_.body_length     = this->declare_parameter<double>("body_length",     geom_.body_length);
    geom_.body_width      = this->declare_parameter<double>("body_width",      geom_.body_width);
    geom_.body_gap        = this->declare_parameter<double>("body_gap",        geom_.body_gap);
    geom_.body_thickness  = this->declare_parameter<double>("body_thickness",  geom_.body_thickness);
    geom_.flipper_length  = this->declare_parameter<double>("flipper_length",  geom_.flipper_length);
    geom_.flipper_width   = this->declare_parameter<double>("flipper_width",   geom_.flipper_width);
    geom_.wheel_radius    = this->declare_parameter<double>("wheel_radius",    geom_.wheel_radius);
    geom_.flipper_position = this->declare_parameter<double>("flipper_position", geom_.flipper_position);
    use_geometrical_parameters_ = this->declare_parameter<bool>("use_geometrical_parameters", true);

    
    window_.map_length     = this->declare_parameter<double>("patch_map_length",     window_.map_length);
    window_.map_width      = this->declare_parameter<double>("patch_map_width",      window_.map_width);
    window_.map_resolution = this->declare_parameter<double>("patch_map_resolution", window_.map_resolution);

    if(use_geometrical_parameters_){
      window_.map_length = geom_.body_length + 2.0 * (geom_.flipper_length + geom_.wheel_radius) + 2*window_.map_resolution;
      window_.map_width  = 2*geom_.flipper_position + geom_.flipper_width + 2*window_.map_resolution;
      convex_.alpha_vertical   = geom_.body_length / 2.0 + geom_.flipper_length + geom_.wheel_radius;
      convex_.alpha_horizontal = geom_.flipper_position + geom_.flipper_width / 2.0;
      convex_.z_max            = geom_.body_length + geom_.flipper_length;
      convex_.z_min            = -convex_.z_max;
      convex_.eugrid_dist      = geom_.body_length / 2.0 + geom_.flipper_length + geom_.wheel_radius;
      convex_.median_window    = 3;
      convex_.median_iters     = 50;
    }

    
    use_search_window_ = this->declare_parameter<bool>("search_window.enable", true);
    search_center_x_   = this->declare_parameter<double>("search_window.center_x", 3.0);
    search_center_y_   = this->declare_parameter<double>("search_window.center_y", 0.0);
    search_length_     = this->declare_parameter<double>("search_window.length", 8.0);
    search_width_      = this->declare_parameter<double>("search_window.width",  4.0);
    costmap_update_mode_ = this->declare_parameter<std::string>("costmap_update_mode", "full");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom");
    base_window_length_ = this->declare_parameter<double>("base_frame_window.length", 2.4);
    base_window_width_ = this->declare_parameter<double>("base_frame_window.width", 2.4);
    auto_build_costmap_ = this->declare_parameter<bool>("auto_build_costmap", false);
    rebuild_on_map_update_ = this->declare_parameter<bool>("rebuild_on_map_update", false);
    freeze_on_goal_ = this->declare_parameter<bool>("freeze_on_goal", false);
    mode_topic_ = this->declare_parameter<std::string>(
        "mode_topic", "/incremental_navigation/mode");

    
    polynomial_structure_ = this->declare_parameter<std::string>("polynomial_structure",
        std::string("x_0^0*x_1^0"
                    "+x_0^1+x_1^1"
                    "+x_0^2+x_0^1*x_1^1+x_1^2"
                    "+x_0^3+x_0^2*x_1^1+x_0^1*x_1^2+x_1^3"
                    "+x_0^4+x_0^3*x_1^1+x_0^2*x_1^2+x_0^1*x_1^3+x_1^4"));

    
    csv_base_path_ = this->declare_parameter<std::string>("csv_base_path", std::string("/tmp/csv"));

    
    dbg_enable_ = this->declare_parameter<bool>("debug.enable", false);
    dbg_once_   = this->declare_parameter<bool>("debug.once",   true);

    
    this->declare_parameter("debug.poses", std::vector<double>{});
    auto v = this->get_parameter("debug.poses").as_double_array();
    dbg_poses_.clear();
    if (!v.empty() && (v.size() % 3 == 0)) {
        for (size_t k = 0; k < v.size(); k += 3) {
            DebugPose p;
            p.x = v[k+0];
            p.y = v[k+1];
            p.yaw = v[k+2];
            p.enable = true;
            dbg_poses_.push_back(p);
        }
    } else if (dbg_enable_) {
        double x = this->declare_parameter<double>("debug.x",   0.0);
        double y = this->declare_parameter<double>("debug.y",   0.0);
        double yaw = this->declare_parameter<double>("debug.yaw", 0.0);
        dbg_poses_.push_back(DebugPose{x, y, yaw, true});
    }

    nav_goal_enable_ = this->declare_parameter<bool>("debug.nav_goal_enable", false);
    nav_goal_topic_  = this->declare_parameter<std::string>("debug.nav_goal_topic", std::string("/move_base_simple/goal"));

    
    sub_ = this->create_subscription<grid_map_msgs::msg::GridMap>(
        input_topic_, rclcpp::QoS(1).transient_local(),
        std::bind(&GlobalCostmapBuilder::cb, this, std::placeholders::_1));
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, 20,
        [this](nav_msgs::msg::Odometry::SharedPtr msg) {
            std::lock_guard<std::mutex> lk(odom_mtx_);
            odom_ = *msg;
            have_odom_ = true;
        });
    mode_sub_ = this->create_subscription<std_msgs::msg::String>(
        mode_topic_, rclcpp::QoS(10).reliable(),
        [this](const std_msgs::msg::String::SharedPtr msg) {
          if (msg->data != "global") return;
          std::lock_guard<std::mutex> lk(nav_goal_mtx_);
          if (global_mode_frozen_) return;
          global_mode_frozen_ = true;
          RCLCPP_INFO(this->get_logger(),
                      "switched to global mode; elevation_in and costmap are frozen");
        });

    pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
        output_topic_, rclcpp::QoS(1).transient_local());
    benchmark_pub_ = this->create_publisher<std_msgs::msg::String>(
        "~/benchmark", rclcpp::QoS(10).reliable());

    if (publish_rate_ > 0.0) {
        timer_ = rclcpp::create_timer(
            this, this->get_clock(),
            rclcpp::Duration::from_seconds(1.0 / publish_rate_),
            std::bind(&GlobalCostmapBuilder::onTimer, this));
    }

    save_csv_srv_ = this->create_service<std_srvs::srv::SetBool>(
        "~/save_csv",
        std::bind(&GlobalCostmapBuilder::onSaveCsv, this, std::placeholders::_1, std::placeholders::_2));

    if (nav_goal_enable_) {
        nav_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            nav_goal_topic_, 1,
            std::bind(&GlobalCostmapBuilder::onNavGoal, this, std::placeholders::_1));
        RCLCPP_DEBUG(this->get_logger(), "nav-goal debug topic: %s",
                     nav_goal_topic_.c_str());
    }

    build_costmap_srv_ = this->create_service<std_srvs::srv::SetBool>(
        "~/build_costmap",
        std::bind(&GlobalCostmapBuilder::onBuildCostmap, this, std::placeholders::_1, std::placeholders::_2));

    
    evaluator_ = std::make_unique<TerrainPatchEvaluator>();
    evaluator_->setPatchWindow(window_);
    evaluator_->setRobotGeometry(geom_);
    evaluator_->setFlipperAwareContactRatio(
      use_flipper_aware_contact_ratio_);
    evaluator_->setMethods(
        static_cast<TerrainPatchEvaluator::ReferenceType>(reference_type_),
        static_cast<TerrainPatchEvaluator::Method>(method_body_),
        static_cast<TerrainPatchEvaluator::Method>(method_flipper_)
    );
    evaluator_->setPolynomialStructure(polynomial_structure_);
    evaluator_->setConvexParams(convex_);

}

void GlobalCostmapBuilder::onBuildCostmap(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res)
{
  {
    std::lock_guard<std::mutex> lk(nav_goal_mtx_);
    if (global_mode_frozen_) {
      res->success = false;
      res->message = "global mode is active; costmap is frozen.";
      return;
    }
  }
  if (!req->data) {
    res->success = true;
    res->message = "build_costmap canceled.";
    return;
  }

  grid_map::GridMap in_copy, roi_copy;
  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    if (!has_map_) {
      res->success = false;
      res->message = "No map received yet.";
      return;
    }
    in_copy = last_in_;
  }

  const bool local_mode = useBaseFrameWindowMode();
  const bool extracted = local_mode ?
    extractBaseFrameWindow(in_copy, roi_copy) :
    extractSearchWindow(in_copy, roi_copy);
  if (!extracted) {
    res->success = false;
    res->message = "ROI extraction failed.";
    return;
  }

  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    last_roi_ = roi_copy;
    has_roi_ = true;
  }

  const auto costmap_input = prepareInputForCostmap(roi_copy);
  grid_map::GridMap previous_input;
  const grid_map::GridMap* previous_ptr = nullptr;
  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    if (has_last_costmap_input_) {
      previous_input = last_costmap_input_;
      previous_ptr = &previous_input;
    }
  }
  const auto recompute_mask = makeChangedCellMask(costmap_input, previous_ptr);
  evaluator_->setInputMap(costmap_input, height_layer_);
  buildAndPublish(costmap_input, local_mode, local_mode,
                  recompute_mask.empty() ? nullptr : &recompute_mask);
  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    last_costmap_input_ = costmap_input;
    has_last_costmap_input_ = true;
  }
  res->success = true;
  res->message = "build_costmap fired.";
}

void GlobalCostmapBuilder::cb(const grid_map_msgs::msg::GridMap::SharedPtr msg)
{
  bool frozen_on_goal = false;
  {
    std::lock_guard<std::mutex> lk(nav_goal_mtx_);
    frozen_on_goal = global_mode_frozen_ ||
      (freeze_on_goal_ && costmap_frozen_on_goal_);
  }
  if (frozen_on_goal) {
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "[GlobalCostmapBuilder] costmap is frozen after goal; ignoring grid_map update.");
    return;
  }

  grid_map::GridMap in;
  grid_map::GridMapRosConverter::fromMessage(*msg, in);

  if (!in.exists(height_layer_)) {
    RCLCPP_ERROR(this->get_logger(), "Input grid_map has no height layer: %s", height_layer_.c_str());
    return;
  }

  grid_map::GridMap roi;
  const bool local_mode = useBaseFrameWindowMode();
  const bool extracted = local_mode ?
    extractBaseFrameWindow(in, roi) :
    extractSearchWindow(in, roi);
  if (!extracted) {
    RCLCPP_WARN(this->get_logger(), "[GlobalCostmapBuilder] ROI extraction failed in cb().");
    return;
  }

  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    last_in_  = in;
    has_map_  = true;
    last_roi_ = roi;
    has_roi_  = true;
  }

  if (rebuild_on_map_update_) {
    const auto costmap_input = prepareInputForCostmap(roi);
    grid_map::GridMap previous_input;
    const grid_map::GridMap* previous_ptr = nullptr;
    {
      std::lock_guard<std::mutex> lk(map_mtx_);
      if (has_last_costmap_input_) {
        previous_input = last_costmap_input_;
        previous_ptr = &previous_input;
      }
    }
    const auto recompute_mask = makeChangedCellMask(costmap_input, previous_ptr);
    evaluator_->setInputMap(costmap_input, height_layer_);
    buildAndPublish(costmap_input, local_mode, local_mode,
                    recompute_mask.empty() ? nullptr : &recompute_mask);
    {
      std::lock_guard<std::mutex> lk(map_mtx_);
      last_costmap_input_ = costmap_input;
      has_last_costmap_input_ = true;
    }
  } else if (auto_build_costmap_ && !auto_build_completed_) {
    
    
    auto_build_completed_ = true;
    RCLCPP_INFO(this->get_logger(),
                "[GlobalCostmapBuilder] Auto-building from the first valid grid map.");
    const auto costmap_input = prepareInputForCostmap(roi);
    evaluator_->setInputMap(costmap_input, height_layer_);
    buildAndPublish(costmap_input, local_mode, local_mode);
    {
      std::lock_guard<std::mutex> lk(map_mtx_);
      last_costmap_input_ = costmap_input;
      has_last_costmap_input_ = true;
    }
  }
}

void GlobalCostmapBuilder::onTimer()
{
  if (!dbg_enable_) {
    disableAllDebugPoses();
    if (nav_goal_slot_active_) {
      evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
      nav_goal_slot_active_ = false;
      nav_goal_slot_id_active_.clear();
    }
    return;
  }

  grid_map::GridMap roi_copy;
  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    if (!has_roi_) return;
    roi_copy = last_roi_;
  }

  const auto costmap_input = prepareInputForCostmap(roi_copy);
  evaluator_->setInputMap(costmap_input, height_layer_);

  bool have_nav_goal = false;
  Pose2D nav_pose;
  {
    std::lock_guard<std::mutex> lk(nav_goal_mtx_);
    have_nav_goal = (nav_goal_enable_ && nav_goal_valid_);
    if (have_nav_goal) {
      nav_pose = nav_goal_pose_;
      RCLCPP_DEBUG(this->get_logger(), "debug nav goal: (%.2f, %.2f, %.1f deg)",
                   nav_pose.x, nav_pose.y, nav_pose.yaw * 180.0 / M_PI);
    }
  }

  const std::string dbg_prefix = "/patch_debug";

  if (dbg_once_ && dbg_fired_once_) {
    disableAllDebugPoses();
    if (nav_goal_slot_active_) {
      evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
      nav_goal_slot_active_ = false;
      nav_goal_slot_id_active_.clear();
    }
    return;
  }

  for (const auto& p : dbg_poses_) {
    if (!p.enable) continue;
    Pose2D pose{p.x, p.y, p.yaw};
    debugEvaluatePose(pose, dbg_prefix);
  }

  if (have_nav_goal) {
    const std::string new_id = makeSlotId(nav_pose.x, nav_pose.y, nav_pose.yaw);
    if (nav_goal_slot_active_ && nav_goal_slot_id_active_ != new_id) {
      evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
      nav_goal_slot_active_ = false;
      nav_goal_slot_id_active_.clear();
    }

    debugEvaluatePose(nav_pose, dbg_prefix);
    nav_goal_slot_id_active_ = new_id;
    nav_goal_slot_active_ = true;
  } else {
    if (nav_goal_slot_active_) {
      evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
      nav_goal_slot_active_ = false;
      nav_goal_slot_id_active_.clear();
    }
  }

  if (dbg_once_) {
    dbg_fired_once_ = true;
    disableAllDebugPoses();
    if (nav_goal_slot_active_) {
      evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
      nav_goal_slot_active_ = false;
      nav_goal_slot_id_active_.clear();
    }
  }
}

void GlobalCostmapBuilder::debugEvaluatePose(
    const Pose2D& pose,
    const std::string& dbg_prefix)
{
  const std::string slot_id = makeSlotId(pose.x, pose.y, pose.yaw);
  const std::string topic   = makeTopic(dbg_prefix, slot_id);

  evaluator_->enableDebugSlot(slot_id, this->shared_from_this(), topic);
  evaluator_->setDebugActive(true);
  evaluator_->setConvexParams(convex_);
  dbg_slot_active_[slot_id] = true;

  (void)evaluator_->evaluate(pose);
}

void GlobalCostmapBuilder::disableDebugPose(const Pose2D& pose)
{
  const std::string slot_id = makeSlotId(pose.x, pose.y, pose.yaw);

  auto it = dbg_slot_active_.find(slot_id);
  if (it != dbg_slot_active_.end() && it->second) {
    evaluator_->disableDebugSlot(slot_id);
    it->second = false;
  }
}

void GlobalCostmapBuilder::disableAllDebugPoses()
{
  for (auto& kv : dbg_slot_active_) {
    if (kv.second) {
      evaluator_->disableDebugSlot(kv.first);
      kv.second = false;
    }
  }
  dbg_slot_active_.clear();
}

std::string GlobalCostmapBuilder::layerName(const std::string &base_name, int yaw_index) const
{
    double t = static_cast<double>(yaw_index) / static_cast<double>(yaw_bins_);
    int deg = (int)std::llround(yaw_min_ + t * (yaw_max_ - yaw_min_));

    if (deg <= -180) deg += 360;
    if (deg >  180)  deg -= 360;

    char buf[128];
    std::snprintf(buf, sizeof(buf), "%s_%d", base_name.c_str(), deg);
    return std::string(buf);
}

double GlobalCostmapBuilder::yawAtBin(int i) const
{
    if (yaw_bins_ <= 1) return 0.0;
    const double t = static_cast<double>(i) / static_cast<double>(yaw_bins_);
    const double yaw_deg = yaw_min_ + t * (yaw_max_ - yaw_min_);
    return yaw_deg * M_PI / 180.0;
}

double GlobalCostmapBuilder::getValueByBaseName(const std::string& base, const PatchResult& r)
{
    if      (base == "pitch")         return r.pitch;
    else if (base == "roll")          return r.roll;
    else if (base == "z_contact")     return r.z_body_center;
    else if (base == "contact_ratio") return r.contact_ratio;
    else if (base == "flipper_fl")    return r.flipper.fl;
    else if (base == "flipper_fr")    return r.flipper.fr;
    else if (base == "flipper_bl")    return r.flipper.bl;
    else if (base == "flipper_br")    return r.flipper.br;
    else if (base == "cost_total")    return totalCostFromPatchResult(r);
    return std::numeric_limits<double>::quiet_NaN();
}

void GlobalCostmapBuilder::buildAndPublish(const grid_map::GridMap &in)
{
    buildAndPublish(in, false, false);
}

grid_map::GridMap GlobalCostmapBuilder::prepareInputForCostmap(
    const grid_map::GridMap& in) const
{
    grid_map::GridMap out = in;
    if (!out.exists(height_layer_)) return out;

    
    
    if (elevation_median_filter_enable_) applyElevationMedianFilter(out);

    if (assume_unknown_as_odom_z0_) {
      auto& height = out[height_layer_];
      int filled = 0;
      for (grid_map::GridMapIterator it(out); !it.isPastEnd(); ++it) {
          float& z = height((*it)(0), (*it)(1));
          if (std::isfinite(z)) continue;
          z = static_cast<float>(unknown_assumed_height_);
          ++filled;
      }

      if (filled > 0) {
          RCLCPP_DEBUG(
              this->get_logger(),
              "[GlobalCostmapBuilder] filled %d unknown height cells as odom z=%.3f.",
              filled, unknown_assumed_height_);
      }
    }

    return out;
}

void GlobalCostmapBuilder::applyElevationMedianFilter(grid_map::GridMap& map) const
{
    if (!map.exists(height_layer_) || elevation_median_filter_window_ <= 1) return;

    const auto source = map[height_layer_];
    auto filtered = source;
    const int radius = elevation_median_filter_window_ / 2;
    std::vector<float> neighborhood;
    neighborhood.reserve(static_cast<size_t>(
        elevation_median_filter_window_ * elevation_median_filter_window_));

    for (int row = 0; row < source.rows(); ++row) {
      for (int col = 0; col < source.cols(); ++col) {
        
        
        if (std::isfinite(source(row, col))) continue;
        neighborhood.clear();
        for (int dr = -radius; dr <= radius; ++dr) {
          const int neighbor_row = row + dr;
          if (neighbor_row < 0 || neighbor_row >= source.rows()) continue;
          for (int dc = -radius; dc <= radius; ++dc) {
            const int neighbor_col = col + dc;
            if (neighbor_col < 0 || neighbor_col >= source.cols()) continue;
            const float value = source(neighbor_row, neighbor_col);
            if (std::isfinite(value)) neighborhood.push_back(value);
          }
        }
        if (neighborhood.empty()) continue;
        const auto middle = neighborhood.begin() +
          static_cast<std::ptrdiff_t>(neighborhood.size() / 2);
        std::nth_element(neighborhood.begin(), middle, neighborhood.end());
        filtered(row, col) = *middle;
      }
    }
    map[height_layer_] = std::move(filtered);
}

std::vector<uint8_t> GlobalCostmapBuilder::makeChangedCellMask(
    const grid_map::GridMap& current,
    const grid_map::GridMap* previous) const
{
    if (!recompute_changed_cells_only_ || !useBaseFrameWindowMode()) {
        return {};
    }

    grid_map::GridMap output_geometry;
    output_geometry.setGeometry(current.getLength(), xy_step_, current.getPosition());
    const auto size = output_geometry.getSize();
    const int rows = static_cast<int>(size(0));
    const int cols = static_cast<int>(size(1));
    std::vector<uint8_t> changed(static_cast<size_t>(rows * cols), previous ? 0 : 1);

    if (previous) {
        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < cols; ++j) {
                grid_map::Position position;
                const grid_map::Index index(i, j);
                if (!output_geometry.getPosition(index, position) ||
                    !current.isInside(position) || !previous->isInside(position)) {
                    changed[static_cast<size_t>(i * cols + j)] = 1;
                    continue;
                }

                const float current_z = current.atPosition(height_layer_, position);
                const float previous_z = previous->atPosition(height_layer_, position);
                const bool current_finite = std::isfinite(current_z);
                const bool previous_finite = std::isfinite(previous_z);
                if (current_finite != previous_finite ||
                    (current_finite && std::abs(current_z - previous_z) >
                                           terrain_change_height_epsilon_)) {
                    changed[static_cast<size_t>(i * cols + j)] = 1;
                }
            }
        }
    }

    const int padding_cells = static_cast<int>(
        std::ceil(std::max(0.0, terrain_change_recompute_padding_) / xy_step_));
    if (padding_cells > 0) {
        const auto seeds = changed;
        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < cols; ++j) {
                if (!seeds[static_cast<size_t>(i * cols + j)]) continue;
                for (int di = -padding_cells; di <= padding_cells; ++di) {
                    for (int dj = -padding_cells; dj <= padding_cells; ++dj) {
                        const int ni = i + di;
                        const int nj = j + dj;
                        if (ni >= 0 && ni < rows && nj >= 0 && nj < cols) {
                            changed[static_cast<size_t>(ni * cols + nj)] = 1;
                        }
                    }
                }
            }
        }
    }

    const auto changed_count = std::count(changed.begin(), changed.end(), uint8_t{1});
    RCLCPP_DEBUG(this->get_logger(),
                "[GlobalCostmapBuilder] terrain delta update: %zu/%zu cells selected.",
                static_cast<size_t>(changed_count), changed.size());
    return changed;
}

void GlobalCostmapBuilder::buildAndPublish(
    const grid_map::GridMap &in,
    bool restrict_to_base_window,
    bool accumulate_output,
    const std::vector<uint8_t>* recompute_mask)
{
    const auto benchmark_started = std::chrono::steady_clock::now();
    const std::string dbg_prefix = "/patch_debug";
    bool have_nav_goal = false;
    Pose2D nav_pose;
    {
        std::lock_guard<std::mutex> lk(nav_goal_mtx_);
        have_nav_goal = (nav_goal_enable_ && nav_goal_valid_);
        if (have_nav_goal) nav_pose = nav_goal_pose_;
    }

    if (dbg_enable_ && !(dbg_once_ && dbg_fired_once_)) {
        for (const auto& p : dbg_poses_) {
            if (!p.enable) continue;
            const std::string slot_id = makeSlotId(p.x, p.y, p.yaw);
            const std::string topic   = makeTopic(dbg_prefix, slot_id);
            evaluator_->enableDebugSlot(slot_id, this->shared_from_this(), topic);
            dbg_slot_active_[slot_id] = true;
        }
        if (have_nav_goal) {
            const std::string slot_id = makeSlotId(nav_pose.x, nav_pose.y, nav_pose.yaw);
            const std::string topic   = makeTopic(dbg_prefix, slot_id);

            if (nav_goal_slot_active_ && nav_goal_slot_id_active_ != slot_id) {
                evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
                nav_goal_slot_active_ = false;
                nav_goal_slot_id_active_.clear();
            }

            evaluator_->enableDebugSlot(slot_id, this->shared_from_this(), topic);
            nav_goal_slot_id_active_ = slot_id;
            nav_goal_slot_active_ = true;
        } else {
            if (nav_goal_slot_active_) {
                evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
                nav_goal_slot_active_ = false;
                nav_goal_slot_id_active_.clear();
            }
        }
    } else {
        for (auto& kv : dbg_slot_active_) {
            if (kv.second) evaluator_->disableDebugSlot(kv.first);
        }
        dbg_slot_active_.clear();
        if (nav_goal_slot_active_) {
            evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
            nav_goal_slot_active_ = false;
            nav_goal_slot_id_active_.clear();
        }
    }

    grid_map::GridMap out;
    out.setFrameId(in.getFrameId());
    out.setGeometry(in.getLength(), xy_step_, in.getPosition());
    out.setTimestamp(this->now().nanoseconds());

    out.add("elevation_in");
    out["elevation_in"].setConstant(std::numeric_limits<float>::quiet_NaN());

    const std::string src_elev =
        in.exists("elevation") ? "elevation" :
        (in.exists("elevation_in") ? "elevation_in" : "");

    if (src_elev.empty()) {
        RCLCPP_WARN(this->get_logger(), "[GlobalCostmapBuilder] no elevation source layer in input map.");
    } else {
        for (grid_map::GridMapIterator it(out); !it.isPastEnd(); ++it) {
            grid_map::Position p;
            if (!out.getPosition(*it, p)) continue;
            if (!in.isInside(p)) continue;
            float z = in.atPosition(src_elev, p);
            if (!std::isfinite(z)) continue;
            out.at("elevation_in", *it) = z;
        }
    }

    const int Y = yaw_bins_;
    const int B = static_cast<int>(out_layer_bases_.size());
    for (int bi = 0; bi < B; ++bi) {
        for (int yi = 0; yi < Y; ++yi) {
            const std::string ln = layerName(out_layer_bases_[bi], yi);
            out.add(ln);
            out[ln].setConstant(std::numeric_limits<float>::quiet_NaN());
        }
    }

    const auto sz = out.getSize();
    const int rows = static_cast<int>(sz(0));
    const int cols = static_cast<int>(sz(1));
    const int N = rows * cols;
    long long evaluated_configurations = 0;
    long long valid_configurations = 0;
    double configuration_prediction_total_ms = 0.0;
    double geometric_process_total_us = 0.0;
    double geometric_process_squared_total_us2 = 0.0;
    double polynomial_fit_total_us = 0.0;
    double polynomial_fit_squared_total_us2 = 0.0;
    double fit_to_prediction_total_us = 0.0;
    double fit_to_prediction_squared_total_us2 = 0.0;

    std::vector<std::vector<grid_map::Matrix*>> mats(B, std::vector<grid_map::Matrix*>(Y, nullptr));
    for (int bi = 0; bi < B; ++bi) {
        for (int yi = 0; yi < Y; ++yi) {
            const std::string ln = layerName(out_layer_bases_[bi], yi);
            mats[bi][yi] = &out[ln];
        }
    }

    std::vector<grid_map::Position> centers(N);
    for (int lin = 0; lin < N; ++lin) {
        const int i = lin / cols;
        const int j = lin % cols;
        grid_map::Position p;
        if (out.getPosition(grid_map::Index(i, j), p)) {
            centers[lin] = p;
        } else {
            centers[lin] = grid_map::Position(
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
        }
    }

#pragma omp parallel reduction(+:evaluated_configurations,valid_configurations,configuration_prediction_total_ms,geometric_process_total_us,geometric_process_squared_total_us2,polynomial_fit_total_us,polynomial_fit_squared_total_us2,fit_to_prediction_total_us,fit_to_prediction_squared_total_us2)
    {
        auto local_eval = evaluator_->clone();
#pragma omp for schedule(static)
        for (int lin = 0; lin < N; ++lin) {
            if (recompute_mask && !(*recompute_mask)[static_cast<size_t>(lin)]) continue;
            const auto& c = centers[lin];
            if (!std::isfinite(c.x()) || !std::isfinite(c.y())) continue;

            const int i = lin / cols;
            const int j = lin % cols;
            if (restrict_to_base_window &&
                !isInsideBaseFrameWindow(c.x(), c.y())) {
                continue;
            }

            for (int yi = 0; yi < Y; ++yi) {
                ++evaluated_configurations;
                const auto configuration_started = std::chrono::steady_clock::now();
                const PatchResult r = local_eval->evaluate(Pose2D{c.x(), c.y(), yawAtBin(yi)});
                configuration_prediction_total_ms +=
                    std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - configuration_started).count();
                if (!r.valid) {
                    RCLCPP_DEBUG(this->get_logger(),
                        "PatchResult invalid at (%d,%d) yaw_bin=%d, skipping.", i, j, yi);
                    continue;
                }
                ++valid_configurations;
                geometric_process_total_us += r.geometric_process_us;
                geometric_process_squared_total_us2 +=
                    r.geometric_process_us * r.geometric_process_us;
                polynomial_fit_total_us += r.polynomial_fit_us;
                polynomial_fit_squared_total_us2 += r.polynomial_fit_us * r.polynomial_fit_us;
                fit_to_prediction_total_us += r.fit_to_prediction_us;
                fit_to_prediction_squared_total_us2 +=
                    r.fit_to_prediction_us * r.fit_to_prediction_us;

                for (int bi = 0; bi < B; ++bi) {
                    const float v = static_cast<float>(getValueByBaseName(out_layer_bases_[bi], r));
                    (*mats[bi][yi])(i, j) = v;
                }
            }
        }
    }

    if (dbg_enable_ && !(dbg_once_ && dbg_fired_once_)) {
        for (const auto& p : dbg_poses_) {
            if (!p.enable) continue;
            Pose2D pose;
            pose.x   = p.x;
            pose.y   = p.y;
            pose.yaw = p.yaw;
            (void)evaluator_->evaluate(pose);
        }

        if (have_nav_goal) {
            (void)evaluator_->evaluate(nav_pose);
        }

        if (dbg_once_) {
            dbg_fired_once_ = true;
            for (auto& kv : dbg_slot_active_) {
                if (kv.second) evaluator_->disableDebugSlot(kv.first);
            }
            dbg_slot_active_.clear();
            if (nav_goal_slot_active_) {
                evaluator_->disableDebugSlot(nav_goal_slot_id_active_);
                nav_goal_slot_active_ = false;
                nav_goal_slot_id_active_.clear();
            }
        }
    }

    grid_map::GridMap publish_map = out;
    if (accumulate_output) {
        mergeAccumulatedCostmap(out, publish_map);
    }

    auto out_msg = grid_map::GridMapRosConverter::toMessage(publish_map);
    pub_->publish(*out_msg);

    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - benchmark_started).count();
    std_msgs::msg::String benchmark;
    std::ostringstream json;
    const double geometric_process_mean_us = valid_configurations > 0
        ? geometric_process_total_us / valid_configurations : 0.0;
    const double polynomial_fit_mean_us = valid_configurations > 0
        ? polynomial_fit_total_us / valid_configurations : 0.0;
    const double fit_to_prediction_mean_us = valid_configurations > 0
        ? fit_to_prediction_total_us / valid_configurations : 0.0;
    const double polynomial_fit_variance_us2 = valid_configurations > 1
        ? std::max(0.0,
            (polynomial_fit_squared_total_us2
              - valid_configurations * polynomial_fit_mean_us * polynomial_fit_mean_us)
            / (valid_configurations - 1))
        : 0.0;
    const double fit_to_prediction_variance_us2 = valid_configurations > 1
        ? std::max(0.0,
            (fit_to_prediction_squared_total_us2
              - valid_configurations * fit_to_prediction_mean_us * fit_to_prediction_mean_us)
            / (valid_configurations - 1))
        : 0.0;
    const double geometric_process_variance_us2 = valid_configurations > 1
        ? std::max(0.0,
            (geometric_process_squared_total_us2
              - valid_configurations * geometric_process_mean_us * geometric_process_mean_us)
            / (valid_configurations - 1))
        : 0.0;
    json << std::fixed << std::setprecision(6)
         << "{\"module\":\"directional_costmap\",\"runtime_ms\":" << elapsed_ms
         << ",\"configuration_prediction_ms\":"
         << (evaluated_configurations > 0
               ? configuration_prediction_total_ms / evaluated_configurations : 0.0)
         << ",\"geometric_process_mean_ms\":" << geometric_process_mean_us / 1000.0
         << ",\"geometric_process_std_ms\":" << std::sqrt(geometric_process_variance_us2) / 1000.0
         << ",\"polynomial_fit_mean_ms\":" << polynomial_fit_mean_us / 1000.0
         << ",\"polynomial_fit_std_ms\":" << std::sqrt(polynomial_fit_variance_us2) / 1000.0
         << ",\"fit_to_prediction_mean_ms\":" << fit_to_prediction_mean_us / 1000.0
         << ",\"fit_to_prediction_std_ms\":" << std::sqrt(fit_to_prediction_variance_us2) / 1000.0
         << ",\"map_rows\":" << rows << ",\"map_cols\":" << cols
         << ",\"map_length_x_m\":" << out.getLength().x()
         << ",\"map_length_y_m\":" << out.getLength().y()
         << ",\"resolution_m\":" << out.getResolution()
         << ",\"heading_layers\":" << Y
         << ",\"evaluated_configurations\":" << evaluated_configurations
         << ",\"valid_configurations\":" << valid_configurations << "}";
    benchmark.data = json.str();
    benchmark_pub_->publish(benchmark);
    RCLCPP_INFO(this->get_logger(),
                "Configuration costmap ready: %dx%d cells, %d headings, %.1f s",
                rows, cols, Y, elapsed_ms / 1000.0);

    if (save_csv_requested_) {
        const rclcpp::Time stamp = this->now();
        saveCsvs(in, publish_map, stamp);
        save_csv_requested_ = false;
    }
}

void GlobalCostmapBuilder::onSaveCsv(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res)
{
    save_csv_requested_ = req->data;
    res->success = true;
    res->message = save_csv_requested_ ? "CSV save requested." : "CSV save canceled.";
}

std::string GlobalCostmapBuilder::timeString(const rclcpp::Time &t)
{
    const std::time_t tt = static_cast<std::time_t>(t.seconds());
    std::tm tm{};
    localtime_r(&tt, &tm);

    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y%m%d_%H%M%S");
    const int msec = static_cast<int>((t.nanoseconds() % 1000000000LL) / 1000000LL);
    oss << "_" << std::setw(3) << std::setfill('0') << msec;
    return oss.str();
}

std::string GlobalCostmapBuilder::timeStringForDir(const rclcpp::Time &t)
{
    const std::time_t tt = static_cast<std::time_t>(t.seconds());
    std::tm tm{};
    localtime_r(&tt, &tm);

    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y_%m_%d_%H%M%S");
    return oss.str();
}

void GlobalCostmapBuilder::ensureDir(const std::filesystem::path &p)
{
    std::error_code ec;
    std::filesystem::create_directories(p, ec);
}

void GlobalCostmapBuilder::writeOutLayerCsv(const grid_map::GridMap &out,
                                            const std::string &layer,
                                            const std::filesystem::path &dir,
                                            const std::string &filename) const
{
    ensureDir(dir);
    std::ofstream ofs((dir / filename).string());
    if (!ofs.is_open()) return;

    const auto size = out.getSize();
    const int rows = static_cast<int>(size(0));
    const int cols = static_cast<int>(size(1));

    ofs << "y\\x";
    for (int j = 0; j < cols; ++j) {
        grid_map::Position p;
        out.getPosition(grid_map::Index(0, j), p);
        ofs << "," << std::setprecision(10) << p.x();
    }
    ofs << "\n";

    for (int i = 0; i < rows; ++i) {
        grid_map::Position pr;
        out.getPosition(grid_map::Index(i, 0), pr);
        ofs << std::setprecision(10) << pr.y();

        for (int j = 0; j < cols; ++j) {
            const grid_map::Index idx(i, j);
            float v = std::numeric_limits<float>::quiet_NaN();
            if (out.exists(layer)) v = out.at(layer, idx);

            if (std::isfinite(v)) ofs << "," << std::setprecision(10) << v;
            else ofs << ",";
        }
        ofs << "\n";
    }
}

void GlobalCostmapBuilder::writeMapLayerCsv(const grid_map::GridMap &map,
                                            const std::string &layer,
                                            const std::filesystem::path &dir,
                                            const std::string &filename) const
{
    if (!map.exists(layer)) return;

    ensureDir(dir);
    std::ofstream ofs((dir / filename).string());
    if (!ofs.is_open()) return;

    const auto size = map.getSize();
    const int rows = static_cast<int>(size(0));
    const int cols = static_cast<int>(size(1));

    ofs << "y\\x";
    for (int j = 0; j < cols; ++j) {
        grid_map::Position p;
        map.getPosition(grid_map::Index(0, j), p);
        ofs << "," << std::setprecision(10) << p.x();
    }
    ofs << "\n";

    for (int i = 0; i < rows; ++i) {
        grid_map::Position pr;
        map.getPosition(grid_map::Index(i, 0), pr);
        ofs << std::setprecision(10) << pr.y();

        for (int j = 0; j < cols; ++j) {
            const grid_map::Index idx(i, j);
            const float v = map.at(layer, idx);
            if (std::isfinite(v)) ofs << "," << std::setprecision(10) << v;
            else ofs << ",";
        }
        ofs << "\n";
    }
}

bool GlobalCostmapBuilder::writeLayerPng(const grid_map::GridMap &map,
                                        const std::string &layer,
                                        const std::filesystem::path &dir,
                                        const std::string &filename_png) const
{
    if (!map.exists(layer)) return false;
    ensureDir(dir);

    const auto size = map.getSize();
    const int rows = static_cast<int>(size(0));
    const int cols = static_cast<int>(size(1));

    float vmin = std::numeric_limits<float>::infinity();
    float vmax = -std::numeric_limits<float>::infinity();

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
        const float v = map.at(layer, *it);
        if (!std::isfinite(v)) continue;
        vmin = std::min(vmin, v);
        vmax = std::max(vmax, v);
    }
    if (!std::isfinite(vmin) || !std::isfinite(vmax) || vmax <= vmin) return false;

    cv::Mat img(rows, cols, CV_8UC1, cv::Scalar(0));
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            const float v = map.at(layer, grid_map::Index(i, j));
            if (!std::isfinite(v)) { img.at<uint8_t>(i, j) = 0; continue; }
            const float t = (v - vmin) / (vmax - vmin);
            const int g = (int)std::lround(255.0f * std::clamp(t, 0.0f, 1.0f));
            img.at<uint8_t>(i, j) = (uint8_t)g;
        }
    }

    const auto out_path = (dir / filename_png).string();
    return cv::imwrite(out_path, img);
}

void GlobalCostmapBuilder::saveCsvs(const grid_map::GridMap &in,
                                   const grid_map::GridMap &out,
                                   const rclcpp::Time &stamp) const
{
    const std::string run_dir = timeStringForDir(stamp);
    const std::string ts_file = timeString(stamp);

    for (int yi = 0; yi < yaw_bins_; ++yi)
    {
        std::ostringstream yaw_oss;
        yaw_oss << "yaw_" << std::setw(2) << std::setfill('0') << yi;
        const std::filesystem::path base = std::filesystem::path(csv_base_path_) / run_dir / yaw_oss.str();

        const std::string file_csv = ts_file + ".csv";
        const std::string file_png = ts_file + ".png";

        writeMapLayerCsv(in, height_layer_, base / "elevation_in", file_csv);
        writeLayerPng(in, height_layer_, base / "elevation_in", file_png);

        for (const auto& b : out_layer_bases_) {
            const std::string ln = layerName(b, yi);
            writeOutLayerCsv(out, ln, base / b, file_csv);
            writeLayerPng(out, ln, base / b, file_png);
        }
    }

    RCLCPP_INFO(this->get_logger(), "CSV/PNG saved under: %s",
                (std::filesystem::path(csv_base_path_) / run_dir).string().c_str());
}

void GlobalCostmapBuilder::onNavGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  Pose2D p;
  p.x   = msg->pose.position.x;
  p.y   = msg->pose.position.y;
  p.yaw = yawFromQuat(msg->pose.orientation);

  std::lock_guard<std::mutex> lk(nav_goal_mtx_);
  nav_goal_pose_  = p;
  nav_goal_valid_ = true;
  if (freeze_on_goal_) {
    costmap_frozen_on_goal_ = true;
  }

  RCLCPP_DEBUG(this->get_logger(), "nav goal received: (%.2f, %.2f, %.2f deg)",
               p.x, p.y, p.yaw * 180.0 / M_PI);
  if (freeze_on_goal_) {
    RCLCPP_INFO(this->get_logger(),
                "[GlobalCostmapBuilder] costmap frozen on goal; subsequent grid_map updates will be ignored.");
  }
}
