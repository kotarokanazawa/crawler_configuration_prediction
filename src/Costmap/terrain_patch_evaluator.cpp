
#include "Costmap/terrain_patch_evaluator.hpp"
#include <chrono>

#include <limits>
#include <cmath>
#include <algorithm>
#include <unordered_map>
#include <sstream>
#include <iomanip>

#include <Eigen/Geometry>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <tf2_ros/transform_broadcaster.h>



namespace {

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

static inline double wrapToPi(double a)
{
  while (a >  M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

static inline bool nearPose(const Pose2D& p, double x, double y, double yaw,
                            double tol_xy, double tol_yaw)
{
  const double dx = p.x - x;
  const double dy = p.y - y;
  if (std::hypot(dx, dy) > tol_xy) return false;
  const double dyaw = wrapToPi(p.yaw - yaw);
  return std::fabs(dyaw) <= tol_yaw;
}

static inline std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r; c.g = g; c.b = b; c.a = a;
  return c;
}

} 



TerrainPatchEvaluator::TerrainPatchEvaluator()
{
  polyFitt_ = std::make_shared<PolynomialFitting>();
}

void TerrainPatchEvaluator::setRobotGeometry(const RobotGeometry& g)
{
  geom_ = g;
  window_.map_length = (geom_.body_length + 2.0*(geom_.flipper_length + geom_.wheel_radius))+2*window_.map_resolution;
  window_.map_width  = (2*geom_.flipper_position + geom_.flipper_width)+2*window_.map_resolution;
}

void TerrainPatchEvaluator::setPatchWindow(const PatchWindow& w) { window_ = w; }

void TerrainPatchEvaluator::setMethods(ReferenceType ref, Method body, Method flipper)
{
  reference_type_ = ref;
  method_body_ = body;
  method_flipper_ = flipper;
}

void TerrainPatchEvaluator::setPolynomialStructure(const std::string& poly_str)
{
  poly_structure_ = poly_str;
  polyFitt_->createFromString(poly_str);
}

void TerrainPatchEvaluator::setInputMap(const grid_map::GridMap& map, const std::string& height_layer)
{
  std::lock_guard<std::mutex> lk(map_mutex_);
  map_ = map;
  height_layer_ = height_layer;
  has_map_ = true;
}

bool TerrainPatchEvaluator::setConvexParams(const ConvexParams& params)
{
  convex_ = params;
  return true;
}

bool TerrainPatchEvaluator::ready() const
{
  std::lock_guard<std::mutex> lk(map_mutex_);
  return has_map_ && map_.exists(height_layer_);
}

std::unique_ptr<TerrainPatchEvaluator> TerrainPatchEvaluator::clone() const
{
  auto p = std::make_unique<TerrainPatchEvaluator>();
  p->geom_ = geom_;
  p->window_ = window_;
  p->use_flipper_aware_contact_ratio_ = use_flipper_aware_contact_ratio_;
  p->capture_convex_envelope_ = capture_convex_envelope_;

  p->method_body_ = method_body_;
  p->method_flipper_ = method_flipper_;
  p->height_layer_ = height_layer_;
  p->poly_structure_ = poly_structure_;
  p->convex_ = convex_;

  {
    std::lock_guard<std::mutex> lk(map_mutex_);
    p->map_ = map_;
    p->has_map_ = has_map_;
  }

  p->polyFitt_ = std::make_shared<PolynomialFitting>();
  if (!p->poly_structure_.empty()) {
    p->polyFitt_->createFromString(p->poly_structure_);
  }

  {
    std::lock_guard<std::mutex> lk(p->debug_mutex_);
    p->debug_slots_.clear();
  }
  {
    std::lock_guard<std::mutex> lk(p->dbg_mtx_);
    p->dbg_pubs_.clear();
  }

  return p;
}



double TerrainPatchEvaluator::processFlipperSampling(const Eigen::Matrix4d& T_world_robot,
                                                     const Eigen::MatrixXd& inputPoints_local,
                                                     double offset_x, double offset_y,
                                                     bool is_front) const
{
  Eigen::Matrix4d T_robot_flipper = createTransform(offset_x, offset_y, 0.0, 0,0,0);
  Eigen::Matrix4d T_world_flipper = T_world_robot * T_robot_flipper;

  Eigen::MatrixXd points_fl = coordinateTransform(inputPoints_local, T_world_flipper.inverse());

  double max_x, min_x;
  if (is_front) {
    max_x = geom_.flipper_length + geom_.wheel_radius;
    min_x = -geom_.wheel_radius;
  } else {
    max_x = geom_.wheel_radius;
    min_x = -(geom_.flipper_length + geom_.wheel_radius);
  }

  Eigen::MatrixXd filtered = filterPointsInRange(points_fl, min_x, max_x,
                                                 -geom_.flipper_width*2.0, geom_.flipper_width*2.0);

  if (filtered.rows() < 6) return 0.0;

  Eigen::Matrix4d T_zoffset = createTransform(0.0,0.0, geom_.wheel_radius, 0.0,0.0,0.0);
  Eigen::MatrixXd filtered_off = coordinateTransform(filtered, T_zoffset);

  double a,b,c;
  if (!calculateLeastSquaresFit(filtered_off, a,b,c, true)) return 0.0;

  double angle = 0.0;
  if (is_front) angle = std::atan2(a, 1.0);
  else          angle = std::atan2(-a, 1.0);
  return angle;
}


void TerrainPatchEvaluator::enableDebugSlot(const std::string& slot_id,
                                            rclcpp::Node::SharedPtr node,
                                            const std::string& topic_base)
{
  std::lock_guard<std::mutex> lk(debug_mutex_);

  auto& slot = debug_slots_[slot_id];
  slot.enabled = true;
  slot.topic_base = topic_base;

  
  auto qos = rclcpp::QoS(1).transient_local();
  slot.submap_pub = node->create_publisher<grid_map_msgs::msg::GridMap>(topic_base + "/submap", qos);
  slot.marker_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(topic_base + "/markers", qos);
  slot.pose_pub   = node->create_publisher<geometry_msgs::msg::PoseStamped>(topic_base + "/pose", qos);
  slot.tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);

  slot.fired_once = false;
}

void TerrainPatchEvaluator::disableDebugSlot(const std::string& slot_id)
{
  std::lock_guard<std::mutex> lk(debug_mutex_);
  debug_slots_.erase(slot_id);
}

void TerrainPatchEvaluator::setForcedDebugSlot(const std::string& slot_id, bool enable)
{
  std::lock_guard<std::mutex> lk(forced_dbg_mtx_);
  forced_debug_enabled_ = enable;
  forced_slot_id_ = slot_id;
}

void TerrainPatchEvaluator::publishDebug(const std::string& slot_id,
                                         const Pose2D& pose,
                                         const PatchResult& r,
                                         const grid_map::GridMap& submap) const
{
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr submap_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
  {
    std::lock_guard<std::mutex> lk(debug_mutex_);
    auto it = debug_slots_.find(slot_id);
    if (it == debug_slots_.end()) return;
    if (!it->second.enabled) return;

    submap_pub = it->second.submap_pub;
    marker_pub = it->second.marker_pub;
    pose_pub   = it->second.pose_pub;
    tf_broadcaster = it->second.tf_broadcaster;
  }
  if (!submap_pub && !marker_pub && !pose_pub) return;

  const rclcpp::Time stamp = rclcpp::Clock(RCL_ROS_TIME).now();
  const std::string frame = "map";
  const std::string slot_frame = submap.getFrameId().empty() ? std::string("map") : submap.getFrameId();

  
  if (submap_pub) {
    auto m = grid_map::GridMapRosConverter::toMessage(submap);
    m->header.stamp = stamp;
    m->header.frame_id = slot_frame;
    submap_pub->publish(*m);
  }

  geometry_msgs::msg::PoseStamped ps;

  
  if (pose_pub) {
    ps.header.stamp = stamp;
    ps.header.frame_id = frame;
    ps.pose.position.x = pose.x;
    ps.pose.position.y = pose.y;
    ps.pose.position.z = r.z_contact + r.z_offset;

    tf2::Quaternion q;
    q.setRPY(r.roll, r.pitch, pose.yaw);
    ps.pose.orientation = tf2::toMsg(q);

    pose_pub->publish(ps);
  }

  visualization_msgs::msg::MarkerArray ma;

  
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    m.header.stamp = stamp;
    m.ns = "patch_center";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = pose.x;
    m.pose.position.y = pose.y;
    m.pose.position.z = r.z_contact + r.z_offset;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.12;
    m.scale.y = 0.12;
    m.scale.z = 0.12;
    m.color = rgba(1.0f, 0.0f, 1.0f, 0.9f);
    
    ma.markers.push_back(m);
  }

  
  {
    visualization_msgs::msg::Marker a;
    a.header.frame_id = frame;
    a.header.stamp = stamp;
    a.ns = "patch_yaw";
    a.id = 1;
    a.type = visualization_msgs::msg::Marker::ARROW;
    a.action = visualization_msgs::msg::Marker::ADD;
    a.scale.x = 0.03;
    a.scale.y = 0.06;
    a.scale.z = 0.10;
    a.color = rgba(0.0f, 0.0f, 0.0f, 0.9f);

    geometry_msgs::msg::Point p0, p1;
    p0.x = pose.x; p0.y = pose.y; p0.z = r.z_contact + r.z_offset;
    p1.x = pose.x + std::cos(pose.yaw) * 0.4;
    p1.y = pose.y + std::sin(pose.yaw) * 0.4;
    p1.z = r.z_contact + r.z_offset;
    a.points.push_back(p0);
    a.points.push_back(p1);
    ma.markers.push_back(a);
  }

  
  {
    visualization_msgs::msg::Marker t;
    t.header.frame_id = frame;
    t.header.stamp = stamp;
    t.ns = "patch_text";
    t.id = 2;
    t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    t.action = visualization_msgs::msg::Marker::ADD;
    t.pose.position.x = pose.x;
    t.pose.position.y = pose.y;
    t.pose.position.z = r.z_contact + 0.35;
    t.pose.orientation.w = 1.0;
    t.scale.z = 0.12;
    t.color = rgba(0.0f, 0.0f, 0.0f, 1.0f);
    std::ostringstream oss;
    oss.setf(std::ios::fixed); oss << std::setprecision(3);
    oss << "pitch=" << r.pitch << "\n"
        << "roll =" << r.roll  << "\n"
        << "z_height =" << r.z_body_center << "\n"
        << "fl=[" << r.flipper.fl << "," << r.flipper.fr << "," << r.flipper.bl << "," << r.flipper.br << "]\n"
        << "contact=" << r.contact_ratio;
    t.text = oss.str();
    ma.markers.push_back(t);
  }

  
  {
    const std::string layer =
      submap.exists("elevation_convex") ? "elevation_convex" :
      (submap.exists(height_layer_) ? height_layer_ : std::string(""));

    if (!layer.empty()) {
      visualization_msgs::msg::Marker pts;
      pts.header.frame_id = slot_frame;
      pts.header.stamp = stamp;
      pts.ns = "patch_points";
      pts.id = 3;
      pts.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      pts.action = visualization_msgs::msg::Marker::ADD;
      const double s = std::max(0.01, submap.getResolution()*0.5);
      pts.scale.x = s;
      pts.scale.y = s;
      pts.scale.z = s;
      pts.color = rgba(0.2f, 0.8f, 0.2f, 0.7f);

      const auto size = submap.getSize();
      const int stride = 1;
      for (int i = 0; i < size(0); i += stride) {
        for (int j = 0; j < size(1); j += stride) {
          const grid_map::Index idx(i, j);
          const float z = submap.at(layer, idx);
          if (!std::isfinite(z)) continue;

          grid_map::Position wp;
          if (!submap.getPosition(idx, wp)) continue;

          geometry_msgs::msg::Point gp;
          gp.x = wp.x();
          gp.y = wp.y();
          gp.z = z;
          pts.points.push_back(gp);
        }
      }
      ma.markers.push_back(pts);
    }

    geometry_msgs::msg::Pose body_pose;
    body_pose.position.x = 0.0;
    body_pose.position.y = 0.0;
    body_pose.position.z = 0.0;
    tf2::Quaternion q_body_pose(0, 0, 0, 1);
    body_pose.orientation = tf2::toMsg(q_body_pose);
    publishKinematicsModel(body_pose, r.flipper.fl, r.flipper.fr,
                            r.flipper.bl, r.flipper.br,
                            ma, slot_frame + "_robot");
  }

  if (marker_pub) {
    marker_pub->publish(ma);
  }

  
  if (tf_broadcaster) {
    geometry_msgs::msg::TransformStamped tf_map_patch;
    tf_map_patch.header.stamp = stamp;
    tf_map_patch.header.frame_id = frame;
    tf_map_patch.child_frame_id = slot_frame;
    tf_map_patch.transform.translation.x = pose.x;
    tf_map_patch.transform.translation.y = pose.y;
    tf_map_patch.transform.translation.z = 0;
    tf2::Quaternion q;
    q.setRPY(0, 0, pose.yaw);
    tf_map_patch.transform.rotation = tf2::toMsg(q);
    tf_broadcaster->sendTransform(tf_map_patch);

    geometry_msgs::msg::TransformStamped tf_patch_robot;
    tf_patch_robot.header.stamp = stamp;
    tf_patch_robot.header.frame_id = slot_frame;
    tf_patch_robot.child_frame_id = slot_frame + "_robot";
    tf_patch_robot.transform.translation.x = 0.0;
    tf_patch_robot.transform.translation.y = 0.0;
    tf_patch_robot.transform.translation.z = r.z_contact + r.z_offset;
    q.setRPY(r.roll, r.pitch, 0.0);
    tf_patch_robot.transform.rotation = tf2::toMsg(q);
    tf_broadcaster->sendTransform(tf_patch_robot);
  }
}

static inline double powi(double a, int n)
{
  double r = 1.0;
  for (int i = 0; i < n; ++i) r *= a;
  return r;
}

static inline double evalPolyZ(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                               double x, double y)
{
  double z = 0.0;
  for (const auto& t : terms) {
    z += t.coefficient * powi(x, t.order_x) * powi(y, t.order_y);
  }
  return z;
}

double calcZElevation(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                      double x, double y,
                      const Eigen::Ref<const Eigen::MatrixXd>& points_local)
{
  double poly_z = 0.0;
  for (const auto& t : terms) {
    if (t.order_x == 0 && t.order_y == 0) {
      poly_z = t.coefficient;
      break;
    }
  }

  const int N = (int)points_local.rows();
  if (N <= 0 || points_local.cols() < 3) return 0.0;

  double min_dist = std::numeric_limits<double>::max();
  double nearest_z = 0.0;
  for (int i = 0; i < N; ++i) {
    double px = points_local(i, 0);
    double py = points_local(i, 1);
    double pz = points_local(i, 2);
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) continue;
    double dist = std::hypot(px - x, py - y);
    if (dist < min_dist) {
      min_dist = dist;
      nearest_z = pz;
    }
  }
  return poly_z - nearest_z;
}

double calcContactRatio(
    const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
    const Eigen::Ref<const Eigen::MatrixXd>& points_local,
    const double& dz,
    const double& belt_gap,
    const double& belt_width,
    const double& robot_length
)
{
    const int N = (int)points_local.rows();
    if (N <= 0 || points_local.cols() < 3) return 0.0;

    const double x_min = -0.5 * robot_length;
    const double x_max =  0.5 * robot_length;

    const double y1_min =  0.5 * belt_gap;
    const double y1_max =  0.5 * belt_gap + belt_width;
    const double y2_min = -0.5 * belt_gap - belt_width;
    const double y2_max = -0.5 * belt_gap;

    auto inBelt = [&](double y)->bool{
        const bool b1 = (y > y1_min && y < y1_max);
        const bool b2 = (y > y2_min && y < y2_max);
        return b1 || b2;
    };

    int total = 0;
    int contact = 0;

    for (int i = 0; i < N; ++i) {
        const double x = points_local(i, 0);
        const double y = points_local(i, 1);
        const double z = points_local(i, 2);

        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

        if (x < x_min || x > x_max) continue;
        if (y > y1_max || y < y2_min) continue;
        if (!inBelt(y)) continue;

        const double zp = evalPolyZ(terms, x, y);
        const double gap = zp - z - dz;

        ++total;
        if (gap < 0.0) ++contact;
    }

    if (total <= 0) return 0.0;
    return static_cast<double>(contact) / static_cast<double>(total);
}



PatchResult TerrainPatchEvaluator::evaluate(const Pose2D& pose) const
{
  PatchResult r;
  r.valid = false;

  bool debug_hit = false;
  std::string slot_id;

  bool forced = false;
  std::string forced_id;
  {
    std::lock_guard<std::mutex> lk(forced_dbg_mtx_);
    forced = forced_debug_enabled_;
    forced_id = forced_slot_id_;
  }

  if (forced) {
    slot_id = forced_id;
    std::lock_guard<std::mutex> lk(debug_mutex_);
    auto it = debug_slots_.find(slot_id);
    debug_hit = (it != debug_slots_.end()) && it->second.enabled;
  } else {
    std::lock_guard<std::mutex> lk(debug_mutex_);
    if (!debug_slots_.empty()) {
      slot_id = makeSlotId(pose.x, pose.y, pose.yaw);
      auto it = debug_slots_.find(slot_id);
      debug_hit = (it != debug_slots_.end()) && it->second.enabled;
    }
  }

  
  grid_map::GridMap sub;
  std::string layer;
  {
    std::lock_guard<std::mutex> lk(map_mutex_);
    if (!has_map_ || !map_.exists(height_layer_)){
      RCLCPP_ERROR(rclcpp::get_logger("TerrainPatchEvaluator"),
                   "evaluate: input map not set or layer '%s' missing.", height_layer_.c_str());
      return r;
    }
    layer = height_layer_;
    bool ok=false;
    double map_radius = std::hypot(window_.map_length, window_.map_width);
    sub = map_.getSubmap(grid_map::Position(pose.x, pose.y),
                         grid_map::Length(map_radius, map_radius), ok);
    if (!ok){
      RCLCPP_ERROR(rclcpp::get_logger("TerrainPatchEvaluator"),
                   "evaluate: getSubmap failed at (%.2f, %.2f).", pose.x, pose.y);
      return r;
    }
  }

  Eigen::MatrixXd points_local, points_local_convex;
  grid_map::GridMap submap;

  grid_map::GridMap map_win = sub;
  if (!map_win.exists(layer))
  {
    RCLCPP_ERROR(rclcpp::get_logger("TerrainPatchEvaluator"),
                 "evaluate: layer '%s' missing in submap.", layer.c_str());
    return r;
  }

  grid_map::Matrix zmat = map_win.get(layer);
  medianFillOnce(zmat, 3);
  map_win.get(layer) = zmat;

  const double half_x = 0.5 * window_.map_length;
  const double half_y = 0.5 * window_.map_width;

  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);

  std::vector<Eigen::Vector3d> pts_local_vec;
  pts_local_vec.reserve(static_cast<size_t>(map_win.getSize()(0) * map_win.getSize()(1)));

  for (grid_map::GridMapIterator it(map_win); !it.isPastEnd(); ++it) {
    const float z = map_win.at(layer, *it);
    if (!std::isfinite(z)) continue;

    grid_map::Position pw;
    if (!map_win.getPosition(*it, pw)) continue;

    const double dx = pw.x() - pose.x;
    const double dy = pw.y() - pose.y;
    const double lx =  c * dx + s * dy;
    const double ly = -s * dx + c * dy;
    if (std::abs(lx) > half_x || std::abs(ly) > half_y) continue;
    pts_local_vec.emplace_back(lx, ly, (double)z);
  }
  if (pts_local_vec.size() < 10){
    RCLCPP_DEBUG(rclcpp::get_logger("TerrainPatchEvaluator"),
                 "evaluate: too few points (%zu) at (%.2f, %.2f).",
                 pts_local_vec.size(), pose.x, pose.y);
    return r;
  }

  points_local.resize(static_cast<int>(pts_local_vec.size()), 3);
  for (int i = 0; i < static_cast<int>(pts_local_vec.size()); ++i) {
    points_local(i, 0) = pts_local_vec[i].x();
    points_local(i, 1) = pts_local_vec[i].y();
    points_local(i, 2) = pts_local_vec[i].z();
  }

  Eigen::Matrix<float, 3, Eigen::Dynamic> X(3, static_cast<int>(pts_local_vec.size()));
  for (int i = 0; i < static_cast<int>(pts_local_vec.size()); ++i) {
    X(0, i) = static_cast<float>(pts_local_vec[i].x());
    X(1, i) = static_cast<float>(pts_local_vec[i].y());
    X(2, i) = static_cast<float>(pts_local_vec[i].z());
  }

  convex_core::GridSpec gs;
  gs.res    = static_cast<float>(window_.map_resolution);
  gs.half_x = static_cast<float>(window_.map_length * 0.5);
  gs.half_y = static_cast<float>(window_.map_width  * 0.5);

  convex_core::Params ap;
  ap.alpha_vertical   = static_cast<float>(convex_.alpha_vertical);
  ap.alpha_horizontal = static_cast<float>(convex_.alpha_horizontal);
  ap.d                = static_cast<float>(convex_.eugrid_dist);
  ap.median_window    = 3;
  ap.median_iters     = 50;
  ap.z_min_rel        = static_cast<float>(convex_.z_min);
  ap.z_max_rel        = static_cast<float>(convex_.z_max);

  const int yaw_deg = 0;
  const auto geometric_process_started = std::chrono::steady_clock::now();
  const convex_core::Grid2D elev = convex_core::processOneYaw_Eigen(X, yaw_deg, gs, ap);
  r.geometric_process_us = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - geometric_process_started).count();

  auto sampleElev = [&](double lx, double ly, double& out_z) -> bool {
    int ix, iy;
    if (!convex_core::worldToIndex(elev, static_cast<float>(lx), static_cast<float>(ly), ix, iy)) return false;
    const float z = elev.m(ix, iy);
    if (!std::isfinite(z)) return false;
    out_z = static_cast<double>(z);
    return true;
  };

  std::vector<float> raw_elevations;
  if (capture_convex_envelope_) {
    raw_elevations.reserve(pts_local_vec.size());
    for (const auto& p : pts_local_vec) raw_elevations.push_back(static_cast<float>(p.z()));
  }

  for (auto& p : pts_local_vec) {
    double z_new;
    if (sampleElev(p.x(), p.y(), z_new)) p.z() = z_new;
  }

  grid_map::GridMap out_submap;
  const std::string frame_id = slot_id.empty() ? std::string("patch_debug") : (slot_id + "_debug");
  out_submap.setFrameId(frame_id);
  out_submap.setTimestamp(rclcpp::Clock(RCL_ROS_TIME).now().nanoseconds());
  out_submap.setGeometry(grid_map::Length(window_.map_length, window_.map_width),
                         window_.map_resolution,
                         grid_map::Position(0.0, 0.0));
  out_submap.add(layer);
  out_submap[layer].setConstant(std::numeric_limits<float>::quiet_NaN());

  grid_map::Matrix sum(out_submap.getSize()(0), out_submap.getSize()(1));
  grid_map::Matrix cnt(out_submap.getSize()(0), out_submap.getSize()(1));
  sum.setZero();
  cnt.setZero();

  for (const auto& p : pts_local_vec) {
    grid_map::Index idx;
    if (!out_submap.getIndex(grid_map::Position(p.x(), p.y()), idx)) continue;
    const double z = p.z();
    if (!std::isfinite(z)) continue;
    sum(idx(0), idx(1)) += static_cast<float>(z);
    cnt(idx(0), idx(1)) += 1.0f;
  }

  for (grid_map::GridMapIterator it(out_submap); !it.isPastEnd(); ++it) {
    const grid_map::Index idx(*it);
    const float cnum = cnt(idx(0), idx(1));
    if (cnum > 0.0f) out_submap.at(layer, idx) = sum(idx(0), idx(1)) / cnum;
    else             out_submap.at(layer, idx) = std::numeric_limits<float>::quiet_NaN();
  }

  for (auto& p : pts_local_vec) {
    grid_map::Index idx;
    if (!out_submap.getIndex(grid_map::Position(p.x(), p.y()), idx)) continue;
    const float zc = out_submap.at(layer, idx);
    if (std::isfinite(zc)) p.z() = static_cast<double>(zc);
  }

  if (capture_convex_envelope_) {
    r.convex_envelope_samples.reserve(pts_local_vec.size());
    for (size_t i = 0; i < pts_local_vec.size(); ++i) {
      const auto& p = pts_local_vec[i];
      if (!std::isfinite(raw_elevations[i]) || !std::isfinite(p.z())) continue;
      r.convex_envelope_samples.push_back(ConvexEnvelopeSample{
        static_cast<float>(p.x()), static_cast<float>(p.y()), raw_elevations[i],
        static_cast<float>(p.z())});
    }
  }

  submap = out_submap;
  points_local_convex.resize(static_cast<int>(pts_local_vec.size()), 3);
  for (int i = 0; i < static_cast<int>(pts_local_vec.size()); ++i) {
    points_local_convex(i, 0) = pts_local_vec[i].x();
    points_local_convex(i, 1) = pts_local_vec[i].y();
    points_local_convex(i, 2) = pts_local_vec[i].z();
  }

  
  std::vector<double> coeffs;
  std::vector<int> order_x, order_y;
  std::vector<crawler_configuration_prediction::msg::PolynomialTerm> terms;
  const auto polynomial_started = std::chrono::steady_clock::now();
  const bool polynomial_ok = trainPolynomial(points_local_convex, coeffs, order_x, order_y, terms);
  r.polynomial_fit_us = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - polynomial_started).count();
  if (!polynomial_ok){
    return r;
  }
  r.terms = terms;

  
  double z_contact = getCoefficient(r.terms, 0, 0);
  double dz_dx = 0.0, dz_dy = 0.0;

  if (method_body_ == Method::POLYNOMIAL) {
    dz_dx = getCoefficient(r.terms, 1, 0);
    dz_dy = getCoefficient(r.terms, 0, 1);
  } else {
    Eigen::MatrixXd sampled =
      filterPointsInRange(points_local_convex,
                          -geom_.body_length/2.0, geom_.body_length/2.0,
                          -geom_.body_width /2.0, geom_.body_width /2.0);
    double a, b, cc;
    if (!calculateLeastSquaresFit(sampled, a, b, cc, false)) return r;
    dz_dx = a; dz_dy = b; z_contact = cc;
  }

  const double pitch = -std::atan2(dz_dx, 1.0);
  const double roll  =  std::atan2(dz_dy, 1.0);
  const double grad_angle = std::atan2(std::sqrt(dz_dx*dz_dx + dz_dy*dz_dy), 1.0);

  r.z_contact = z_contact;
  r.dz_dx = dz_dx;
  r.dz_dy = dz_dy;
  r.pitch = pitch;
  r.roll  = roll;
  r.gradient_angle = grad_angle;

  
  Eigen::Vector3d normal(dz_dx, dz_dy, 1.0);
  normal.normalize();
  const double offset_scale = geom_.wheel_radius / std::cos(grad_angle);
  const Eigen::Vector3d base_off = normal * offset_scale;
  r.z_offset = base_off.z();

  Eigen::Matrix4d T_world_robot =
      createTransform(0.0, 0.0, z_contact, roll, pitch, 0.0) *
      createTransform(base_off.x(), base_off.y(), base_off.z(), 0.0, 0.0, 0.0);

  double z_body_center_elevation = calcZElevation(r.terms, 0.0, 0.0, points_local);
  r.z_body_center = z_body_center_elevation;

  
  if (method_flipper_ == Method::POLYNOMIAL) {
    const double cosx = std::cos(pitch);

    auto flipperGrad = [&](double x, double y)->double{
      double gx, gy;
      gradientFromPoint(r.terms, x, y, gx, gy);
      return -std::atan2(gx, 1.0);
    };

    r.flipper.fl = -flipperGrad( (geom_.body_length/2.0 + geom_.flipper_length/2.0)*cosx,  geom_.flipper_position) + pitch;
    r.flipper.fr = -flipperGrad( (geom_.body_length/2.0 + geom_.flipper_length/2.0)*cosx, -geom_.flipper_position) + pitch;
    r.flipper.bl =  flipperGrad((-geom_.body_length/2.0 - geom_.flipper_length/2.0)*cosx,  geom_.flipper_position) - pitch;
    r.flipper.br =  flipperGrad((-geom_.body_length/2.0 - geom_.flipper_length/2.0)*cosx, -geom_.flipper_position) - pitch;
  } else {
    r.flipper.fl = processFlipperSampling(T_world_robot, points_local_convex,
                                          geom_.body_length/2.0,  geom_.flipper_position, true);
    r.flipper.fr = processFlipperSampling(T_world_robot, points_local_convex,
                                          geom_.body_length/2.0, -geom_.flipper_position, true);
    r.flipper.bl = processFlipperSampling(T_world_robot, points_local_convex,
                                          -geom_.body_length/2.0,  geom_.flipper_position, false);
    r.flipper.br = processFlipperSampling(T_world_robot, points_local_convex,
                                          -geom_.body_length/2.0, -geom_.flipper_position, false);
  }

  
  {
    const double applied_height = 0.02;
    const double contact_length = use_flipper_aware_contact_ratio_
      ? geom_.body_length + 2.0 * (geom_.flipper_length + geom_.wheel_radius)
      : geom_.body_length;
    const double contact_ratio =
      calcContactRatio(r.terms, points_local,
                       applied_height,
                       geom_.body_thickness * std::cos(roll),
                       ((geom_.body_width - geom_.body_thickness) / 2.0) *
                         std::cos(roll),
                       contact_length * std::cos(pitch));
    // calcContactRatio(r.terms, points_local,
    //                    applied_height,
    //                    geom_.body_thickness,
    //                    ((geom_.body_width - geom_.body_thickness) / 2.0),
    //                    contact_length);

    r.contact_ratio = contact_ratio;
  }

  r.fit_to_prediction_us = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - polynomial_started).count();
  r.valid = true;

  if (debug_hit && debug_active_.load()) {
    publishDebug(slot_id, pose, r, submap);
  }

  return r;
}



pcl::PointCloud<TerrainPatchEvaluator::PointT>::Ptr
TerrainPatchEvaluator::gridmapToCloud(grid_map::GridMap& map, const std::string& layer) const
{
  pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    float h = map.at(layer, *it);
    if (!std::isfinite(h)) continue;
    grid_map::Position pos;
    if (!map.getPosition(*it, pos)) continue;
    cloud->points.emplace_back(pos.x(), pos.y(), h);
  }
  return cloud;
}

std::vector<pcl::PointCloud<TerrainPatchEvaluator::PointT>::Ptr>
TerrainPatchEvaluator::splitStripesX(pcl::PointCloud<PointT>::Ptr cloud, double width) const
{
  if (!cloud || cloud->empty() || width <= 0) return {};

  double minx = 1e9, maxx = -1e9;
  for (auto& p : cloud->points) {
    if (std::isnan(p.x)) continue;
    minx = std::min(minx, (double)p.x);
    maxx = std::max(maxx, (double)p.x);
  }
  if (minx > maxx) return {};

  double span = maxx - minx;
  if (span < 1e-9) span = 0.0;

  int bins = (int)(span / width) + 1;
  const int MAX_BINS = 1000000;
  if (bins <= 0 || bins > MAX_BINS) bins = std::min(std::max(bins, 1), MAX_BINS);

  std::vector<pcl::PointCloud<PointT>::Ptr> ret(bins);
  for (auto& rr : ret) rr.reset(new pcl::PointCloud<PointT>);

  for (auto& p : cloud->points) {
    if (std::isnan(p.x)) continue;
    int i = (int)((p.x - minx) / width);
    if (i < 0) i = 0;
    if (i >= bins) i = bins - 1;
    ret[i]->push_back(p);
  }

  return ret;
}



double TerrainPatchEvaluator::getCoefficient(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                                             int order_x, int order_y)
{
  for (const auto& term : terms) {
    if (term.order_x == order_x && term.order_y == order_y) return term.coefficient;
  }
  return 0.0;
}

bool TerrainPatchEvaluator::calculateLeastSquaresFit(const Eigen::MatrixXd& inputPoints,
                                                     double &a, double &b, double &c,
                                                     bool through_origin)
{
  if (inputPoints.cols() != 3 || inputPoints.rows() < 3) return false;

  Eigen::VectorXd X = inputPoints.col(0);
  Eigen::VectorXd Y = inputPoints.col(1);
  Eigen::VectorXd Z = inputPoints.col(2);
  const int N = static_cast<int>(inputPoints.rows());

  if (through_origin) {
    Eigen::MatrixXd A(N,2);
    A.col(0) = X;
    A.col(1) = Y;
    Eigen::Vector2d coeffs = (A.transpose()*A).ldlt().solve(A.transpose()*Z);
    a = coeffs(0); b = coeffs(1); c = 0.0;
    return true;
  } else {
    Eigen::MatrixXd A(N,3);
    A.col(0) = X;
    A.col(1) = Y;
    A.col(2) = Eigen::VectorXd::Ones(N);
    Eigen::Vector3d coeffs = A.colPivHouseholderQr().solve(Z);
    a = coeffs(0); b = coeffs(1); c = coeffs(2);
    return true;
  }
}

Eigen::Matrix4d TerrainPatchEvaluator::createTransform(
    double x, double y, double z,
    double roll, double pitch, double yaw)
{
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d R =
    (Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()) *
     Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
     Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.block<3,3>(0,0) = R;
  T.block<3,1>(0,3) = Eigen::Vector3d(x,y,z);
  return T;
}

bool TerrainPatchEvaluator::trainPolynomial(const Eigen::MatrixXd& points_local,
                                           std::vector<double>& coeffs,
                                           std::vector<int>& order_x,
                                           std::vector<int>& order_y,
                                           std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& out_terms) const
{
  if (points_local.cols() != 3 || points_local.rows() < 10) return false;

  const int N = static_cast<int>(points_local.rows());
  Eigen::MatrixXd inputTrain(N,2);
  Eigen::MatrixXd outputTrain(N,1);
  inputTrain.col(0) = points_local.col(0);
  inputTrain.col(1) = points_local.col(1);
  outputTrain.col(0) = points_local.col(2);

  polyFitt_->train(inputTrain, outputTrain);

  const std::string eq =
    polyFitt_->getPolynomialEquation(coeffs, order_x, order_y);
  (void)eq;

  out_terms.clear();
  out_terms.reserve(coeffs.size());
  for (size_t i = 0; i < coeffs.size(); ++i) {
    crawler_configuration_prediction::msg::PolynomialTerm t;
    t.coefficient = coeffs[i];
    t.order_x = order_x[i];
    t.order_y = order_y[i];
    out_terms.push_back(t);
  }
  return !out_terms.empty();
}

void TerrainPatchEvaluator::verificationTerrainContact(const Eigen::MatrixXd& robot_points_base,
                                                       const Eigen::Matrix4d& T_map_base_link,
                                                       const grid_map::GridMap& terrain_submap,
                                                       double min_contact_height,
                                                       double max_contact_height,
                                                       PatchResult& io) const
{
  Eigen::MatrixXd robot_points_map = coordinateTransform(robot_points_base, T_map_base_link);

  const int point_count = robot_points_map.rows();
  int contact_count = 0;
  int stack_count = 0;

  const std::string layer =
    terrain_submap.exists("elevation_convex") ? "elevation_convex" :
    (terrain_submap.exists(height_layer_) ? height_layer_ : std::string(""));

  if (layer.empty()) {
    io.test_point_count = point_count;
    io.contact_count = 0;
    io.stack_count = 0;
    io.contact_ratio = std::numeric_limits<double>::quiet_NaN();
    io.stack_ratio   = std::numeric_limits<double>::quiet_NaN();
    return;
  }

  for (int i=0;i<point_count;++i) {
    const double x = robot_points_map(i,0);
    const double y = robot_points_map(i,1);
    const double z = robot_points_map(i,2);

    grid_map::Position pos(x,y);
    if (!terrain_submap.isInside(pos)) continue;

    const float terrain_z = terrain_submap.atPosition(layer, pos);
    if (!std::isfinite(terrain_z)) continue;

    const double diff = z - (double)terrain_z;
    if (diff >= min_contact_height && diff <= max_contact_height) contact_count++;
    else if (diff < min_contact_height) stack_count++;
  }

  io.test_point_count = point_count;
  io.contact_count = contact_count;
  io.stack_count = stack_count;

  io.contact_ratio = (point_count>0) ? (double)contact_count / (double)point_count
                                     : std::numeric_limits<double>::quiet_NaN();
  io.stack_ratio   = (point_count>0) ? (double)stack_count / (double)point_count
                                     : std::numeric_limits<double>::quiet_NaN();
}

void TerrainPatchEvaluator::gradientFromPoint(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                                              double x, double y,
                                              double& gx, double& gy)
{
  gx = 0.0; gy = 0.0;
  for (const auto& term : terms) {
    if (term.order_x == 0 && term.order_y == 0) continue;

    if (term.order_x > 0) {
      double cc = term.coefficient * term.order_x
               * std::pow(x, term.order_x - 1) * std::pow(y, term.order_y);
      gx += cc;
    }
    if (term.order_y > 0) {
      double cc = term.coefficient * term.order_y
               * std::pow(x, term.order_x) * std::pow(y, term.order_y - 1);
      gy += cc;
    }
  }
}

double TerrainPatchEvaluator::getHeightFromPoint(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                          double x, double y) const
{
    double height = 0.0;
    for (const auto& term : terms) {
        height += term.coefficient * pow(x, term.order_x) * pow(y, term.order_y);
    }
    return height;
}

Eigen::MatrixXd TerrainPatchEvaluator::coordinateTransform(const Eigen::MatrixXd& points,
                                                           const Eigen::Matrix4d& T)
{
  Eigen::MatrixXd out(points.rows(), 3);
  for (int i=0;i<points.rows();++i) {
    Eigen::Vector4d p(points(i,0), points(i,1), points(i,2), 1.0);
    Eigen::Vector4d tp = T * p;
    out.row(i) = tp.head<3>().transpose();
  }
  return out;
}

Eigen::MatrixXd TerrainPatchEvaluator::TransformPointsFast(const Eigen::MatrixXd& points,
                                                           double x, double y, double z,
                                                           double roll, double pitch, double yaw)
{
  Eigen::AngleAxisd Rx(roll,  Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd Ry(pitch, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd Rz(yaw,   Eigen::Vector3d::UnitZ());
  Eigen::Matrix3d R = (Rz * Ry * Rx).toRotationMatrix();
  Eigen::Vector3d t(x,y,z);

  Eigen::MatrixXd rotated = points * R.transpose();
  return rotated.rowwise() + t.transpose();
}

Eigen::MatrixXd TerrainPatchEvaluator::ContactTestPoints(double length, double width,
                                                         double radius, double resolution)
{
  const double res_rad = resolution / radius;

  const int n_theta_front = (int)((M_PI/2.0) * radius / resolution) + 1;
  const int n_theta_rear  = (int)((M_PI/2.0) * radius / resolution);
  const int n_width_front = (int)(width / resolution) + 1;
  const int n_width_rect  = (int)(width / resolution) + 1;
  const int n_width_rear  = (int)(width / resolution) + 1;
  const int n_length_rect = (int)(length / resolution);

  const int num_front = n_theta_front * n_width_front;
  const int num_rect  = n_length_rect * n_width_rect;
  const int num_rear  = n_theta_rear  * n_width_rear;

  Eigen::MatrixXd pts(num_front + num_rect + num_rear, 3);
  int idx = 0;

  for (int i=0;i<n_theta_front;++i) {
    const double th = i * res_rad;
    for (int j=0;j<n_width_front;++j) {
      const double y = -width/2.0 + j*resolution;
      const double x = radius*std::cos(th) + length/2.0;
      const double z = -radius*std::sin(th);
      pts.row(idx++) << x,y,z;
    }
  }
  for (int i=1;i<=n_length_rect;++i) {
    const double x = length/2.0 - i*resolution;
    for (int j=0;j<n_width_rect;++j) {
      const double y = -width/2.0 + j*resolution;
      const double z = -radius;
      pts.row(idx++) << x,y,z;
    }
  }
  for (int i=0;i<n_theta_rear;++i) {
    const double th = i * res_rad;
    for (int j=0;j<n_width_rear;++j) {
      const double y = -width/2.0 + j*resolution;
      const double x = -radius*std::cos(th) - length/2.0;
      const double z = -radius*std::sin(th);
      pts.row(idx++) << x,y,z;
    }
  }
  return pts;
}

Eigen::MatrixXd TerrainPatchEvaluator::filterPointsInRange(const Eigen::MatrixXd& points,
                                                           double min_x, double max_x,
                                                           double min_y, double max_y)
{
  std::vector<Eigen::Vector3d> sel;
  sel.reserve(points.rows());
  for (int i=0;i<points.rows();++i) {
    const double x = points(i,0);
    const double y = points(i,1);
    if (x >= min_x && x <= max_x && y >= min_y && y <= max_y) {
      sel.emplace_back(points(i,0), points(i,1), points(i,2));
    }
  }
  Eigen::MatrixXd out((int)sel.size(),3);
  for (size_t i=0;i<sel.size();++i) out.row((int)i) = sel[i];
  return out;
}



void TerrainPatchEvaluator::publishKinematicsModel(const geometry_msgs::msg::Pose& pose,
                             double joint_front_left_, double joint_front_right_,
                             double joint_back_left_, double joint_back_right_,
                             visualization_msgs::msg::MarkerArray& marker_array,
                             const std::string & frame_id) const
{
    tf2::Quaternion quat(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    tf2::Matrix3x3 mat(quat);

    tf2::Vector3 flipper_pos_front_left(geom_.body_length/2, geom_.body_width/2, 0.0);
    tf2::Vector3 flipper_pos_front_right(geom_.body_length/2, -geom_.body_width/2, 0.0);
    tf2::Vector3 flipper_pos_back_left(-geom_.body_length/2, geom_.body_width/2, 0.0);
    tf2::Vector3 flipper_pos_back_right(-geom_.body_length/2, -geom_.body_width/2, 0.0);

    tf2::Vector3 pos_com, pos_body_fl, pos_body_fr, pos_body_bl, pos_body_br;
    tf2::Vector3 pos_flipper_fl, pos_flipper_fr, pos_flipper_bl, pos_flipper_br;

    pos_com = tf2::Vector3(pose.position.x, pose.position.y, pose.position.z);
    pos_body_fl = pos_com + mat * flipper_pos_front_left;
    pos_body_fr = pos_com + mat * flipper_pos_front_right;
    pos_body_bl = pos_com + mat * flipper_pos_back_left;
    pos_body_br = pos_com + mat * flipper_pos_back_right;

    for (int i = 0; i < 4; ++i) {
        tf2::Vector3 flipper_pos;
        double joint_angle;
        int is_left = i < 2 ? 1 : -1;
        int is_front = i % 2 == 0 ? 1 : -1;
        switch (i) {
        case 0: flipper_pos = pos_body_fl; joint_angle = joint_front_left_; break;
        case 1: flipper_pos = pos_body_fr; joint_angle = joint_front_right_ + M_PI; break;
        case 2: flipper_pos = pos_body_bl; joint_angle = joint_back_left_ + M_PI; break;
        case 3: flipper_pos = pos_body_br; joint_angle = joint_back_right_; break;
        default: break;
        }

        tf2::Quaternion flipper_quat(0,0,0,1);
        float roll_f = 0;
        if(is_left*is_front==1){ roll_f = M_PI; }
        float pitch_f = 0;
        if(is_left*is_front==-1){ pitch_f = joint_angle; }
        else { pitch_f = -1*joint_angle; }
        float yaw_f = 0;
        if(is_front==-1){ yaw_f = M_PI; }
        flipper_quat.setRPY(roll_f, pitch_f, yaw_f);

        tf2::Quaternion flipper_quat_map = quat * flipper_quat;
        tf2::Matrix3x3 flipper_mat(flipper_quat_map);
        tf2::Matrix3x3 flipper_mat_local(flipper_quat);

        flipper_pos = flipper_pos + flipper_mat * tf2::Vector3(geom_.flipper_length/2, 0.0, 0.0);

        if(i==0) pos_flipper_fl = pos_body_fl + flipper_mat * tf2::Vector3(geom_.flipper_length, 0.0, 0.0);
        else if(i==1) pos_flipper_fr = pos_body_fr + flipper_mat * tf2::Vector3(geom_.flipper_length, 0.0, 0.0);
        else if(i==2) pos_flipper_bl = pos_body_bl + flipper_mat * tf2::Vector3(geom_.flipper_length, 0.0, 0.0);
        else if(i==3) pos_flipper_br = pos_body_br + flipper_mat * tf2::Vector3(geom_.flipper_length, 0.0, 0.0);
    }

    rclcpp::Time now_t = rclcpp::Clock(RCL_ROS_TIME).now();

    visualization_msgs::msg::Marker simple_kinematics_marker;
    simple_kinematics_marker.header.frame_id = frame_id;
    simple_kinematics_marker.header.stamp = now_t;
    simple_kinematics_marker.ns = "simplify_kinematics";
    simple_kinematics_marker.type = visualization_msgs::msg::Marker::SPHERE;
    setMarkerColor(simple_kinematics_marker, 1.0, 0.0, 1.0, 0.8);
    simple_kinematics_marker.id = 0;
    simple_kinematics_marker.pose.position.x = pos_com.x();
    simple_kinematics_marker.pose.position.y = pos_com.y();
    simple_kinematics_marker.pose.position.z = pos_com.z();
    simple_kinematics_marker.scale.x = 0.05;
    simple_kinematics_marker.scale.y = 0.05;
    simple_kinematics_marker.scale.z = 0.05;
    marker_array.markers.push_back(simple_kinematics_marker);

    std::array<tf2::Vector3, 4> body_positions = {pos_body_fl, pos_body_fr, pos_body_bl, pos_body_br};
    for (size_t i = 0; i < body_positions.size(); ++i) {
        simple_kinematics_marker.id = i + 1;
        simple_kinematics_marker.pose.position.x = body_positions[i].x();
        simple_kinematics_marker.pose.position.y = body_positions[i].y();
        simple_kinematics_marker.pose.position.z = body_positions[i].z();
        marker_array.markers.push_back(simple_kinematics_marker);
    }

    std::array<tf2::Vector3, 4> flipper_positions = {pos_flipper_fl, pos_flipper_fr, pos_flipper_bl, pos_flipper_br};
    for (size_t i = 0; i < flipper_positions.size(); ++i) {
        simple_kinematics_marker.id = i + 5;
        simple_kinematics_marker.pose.position.x = flipper_positions[i].x();
        simple_kinematics_marker.pose.position.y = flipper_positions[i].y();
        simple_kinematics_marker.pose.position.z = flipper_positions[i].z();
        marker_array.markers.push_back(simple_kinematics_marker);
    }

    visualization_msgs::msg::Marker simple_kinematics_marker_lines;
    simple_kinematics_marker_lines.header.frame_id = frame_id;
    simple_kinematics_marker_lines.header.stamp = now_t;
    simple_kinematics_marker_lines.ns = "simplify_kinematics_line";
    simple_kinematics_marker_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    setMarkerColor(simple_kinematics_marker_lines, 0.0, 0.0, 0.0, 0.8);
    simple_kinematics_marker_lines.scale.x = 0.01;
    simple_kinematics_marker_lines.id = 9;

    drawLine(simple_kinematics_marker_lines, pos_body_fl, pos_body_fr);
    drawLine(simple_kinematics_marker_lines, pos_body_fr, pos_body_br);
    drawLine(simple_kinematics_marker_lines, pos_body_br, pos_body_bl);
    drawLine(simple_kinematics_marker_lines, pos_body_bl, pos_body_fl);
    drawLine(simple_kinematics_marker_lines, pos_body_fl, pos_body_br);
    drawLine(simple_kinematics_marker_lines, pos_body_fr, pos_body_bl);
    drawLine(simple_kinematics_marker_lines, pos_body_fl, pos_flipper_fl);
    drawLine(simple_kinematics_marker_lines, pos_body_fr, pos_flipper_fr);
    drawLine(simple_kinematics_marker_lines, pos_body_bl, pos_flipper_bl);
    drawLine(simple_kinematics_marker_lines, pos_body_br, pos_flipper_br);
    marker_array.markers.push_back(simple_kinematics_marker_lines);

    std::array<tf2::Vector3, 4> wheel_positions{
        tf2::Vector3( geom_.body_length/2,  geom_.body_gap/2, 0.0),
        tf2::Vector3( geom_.body_length/2, -geom_.body_gap/2, 0.0),
        tf2::Vector3(-geom_.body_length/2,  geom_.body_gap/2, 0.0),
        tf2::Vector3(-geom_.body_length/2, -geom_.body_gap/2, 0.0)
    };

    std::array<tf2::Vector3, 4> wheel_world;
    for(int i=0;i<4;i++){
        wheel_world[i] = pos_com + mat * wheel_positions[i];
    }

    tf2::Quaternion wheel_quat;
    wheel_quat.setRPY(M_PI/2, 0, 0);
    tf2::Quaternion wheel_orient = quat * wheel_quat;

    addWheelSet(marker_array, wheel_world[0], wheel_world[2], wheel_orient, quat, geom_.body_thickness, 100, frame_id);
    addWheelSet(marker_array, wheel_world[1], wheel_world[3], wheel_orient, quat, geom_.body_thickness, 200, frame_id);
    addWheelSet(marker_array, pos_flipper_fl, tf2::Vector3(geom_.body_length/2, geom_.body_width/2, 0.0), wheel_orient, quat, geom_.flipper_width, 300, frame_id);
    addWheelSet(marker_array, pos_flipper_fr, tf2::Vector3(geom_.body_length/2, -geom_.body_width/2, 0.0), wheel_orient, quat, geom_.flipper_width, 400, frame_id);
    addWheelSet(marker_array, pos_flipper_bl, tf2::Vector3(-geom_.body_length/2, geom_.body_width/2, 0.0), wheel_orient, quat, geom_.flipper_width, 500, frame_id);
    addWheelSet(marker_array, pos_flipper_br, tf2::Vector3(-geom_.body_length/2, -geom_.body_width/2, 0.0), wheel_orient, quat, geom_.flipper_width, 600, frame_id);
}

visualization_msgs::msg::Marker TerrainPatchEvaluator::createWheelMarker(
        const tf2::Vector3& pos,
        const tf2::Quaternion& wheel_orient,
        const std::string& ns,
        const double& thickness,
        int id,
        const std::string & frame_id) const
{
    visualization_msgs::msg::Marker cyl;
    cyl.header.frame_id = frame_id;
    cyl.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    cyl.ns = ns;
    cyl.id = id;
    cyl.type = visualization_msgs::msg::Marker::CYLINDER;
    cyl.action = visualization_msgs::msg::Marker::ADD;

    cyl.pose.position.x = pos.x();
    cyl.pose.position.y = pos.y();
    cyl.pose.position.z = pos.z();
    cyl.pose.orientation = tf2::toMsg(wheel_orient);

    cyl.scale.x = geom_.wheel_radius * 2;
    cyl.scale.y = geom_.wheel_radius * 2;
    cyl.scale.z = thickness;

    setMarkerColor(cyl, 0.0, 0.0, 1.0, 1.0);

    return cyl;
}

visualization_msgs::msg::Marker TerrainPatchEvaluator::createConnectorBox(
        const tf2::Vector3& p1,
        const tf2::Vector3& p2,
        const std::string& ns,
        int id,
        double thickness,
        double height,
        const tf2::Quaternion& base_quat,
        const std::string & frame_id) const
{
    (void)base_quat;
    visualization_msgs::msg::Marker rect;
    rect.header.frame_id = frame_id;
    rect.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    rect.ns = ns;
    rect.id = id;
    rect.type = visualization_msgs::msg::Marker::CUBE;
    rect.action = visualization_msgs::msg::Marker::ADD;

    tf2::Vector3 mid = (p1 + p2) * 0.5;
    rect.pose.position.x = mid.x();
    rect.pose.position.y = mid.y();
    rect.pose.position.z = mid.z();

    tf2::Vector3 dir = p1 - p2;
    double pitch = atan2(dir.z(), dir.x());
    double length = dir.length();

    tf2::Quaternion q;
    q.setRPY(0, -pitch, 0);
    rect.pose.orientation = tf2::toMsg(q);
    rect.scale.x = length;
    rect.scale.y = thickness;
    rect.scale.z = height;

    setMarkerColor(rect, 0.2, 0.2, 1.0, 0.8);

    return rect;
}

void TerrainPatchEvaluator::addWheelSet(
        visualization_msgs::msg::MarkerArray& marker_array,
        const tf2::Vector3& front_pos,
        const tf2::Vector3& back_pos,
        const tf2::Quaternion& wheel_orient,
        const tf2::Quaternion& robot_quat,
        const double& thickness,
        int base_id,
        const std::string & frame_id) const
{
    marker_array.markers.push_back(
        createWheelMarker(front_pos, wheel_orient, "wheel_set", thickness, base_id + 0, frame_id)
    );
    marker_array.markers.push_back(
        createWheelMarker(back_pos, wheel_orient, "wheel_set", thickness, base_id + 1, frame_id)
    );
    marker_array.markers.push_back(
        createConnectorBox(front_pos, back_pos, "wheel_set", base_id + 2,
                           thickness, geom_.wheel_radius * 2, robot_quat, frame_id)
    );
}

void TerrainPatchEvaluator::setMarkerColor(visualization_msgs::msg::Marker& marker, float r, float g, float b, float a) const
{
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
}

void TerrainPatchEvaluator::drawLine(visualization_msgs::msg::Marker& marker, const tf2::Vector3& start, const tf2::Vector3& end) const
{
    geometry_msgs::msg::Point p1, p2;
    p1.x = start.x(); p1.y = start.y(); p1.z = start.z();
    p2.x = end.x();   p2.y = end.y();   p2.z = end.z();
    marker.points.push_back(p1);
    marker.points.push_back(p2);
}
