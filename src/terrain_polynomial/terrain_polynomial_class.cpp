#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_core/GridMap.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <mutex>
#include <cmath>
#include <limits>


#include "ConvexHull/convex_core.hpp"

#include "Regression/PolynomialFitting.h"
#include "Visualization/rviz_visualization.h"
#include "crawler_configuration_prediction/msg/polynomial.hpp"
#include "crawler_configuration_prediction/msg/polynomial_term.hpp"

class TerrainPolynomial : public rclcpp::Node {
public:
  TerrainPolynomial()
  : rclcpp::Node("terrain_polynomial"),
    initialized_(false), is_subscribed_gridmap_(false)
  {
    
    body_length_    = this->declare_parameter<double>("body_length",    0.45);
    body_width_     = this->declare_parameter<double>("body_width",     0.45);
    body_gap_       = this->declare_parameter<double>("body_gap",       0.244);
    body_thickness_ = this->declare_parameter<double>("body_thickness", 0.1);
    flipper_length_ = this->declare_parameter<double>("flipper_length", 0.29);
    flipper_position_ = this->declare_parameter<double>("flipper_position", 0.225);
    flipper_width_  = this->declare_parameter<double>("flipper_width",  0.025);
    wheel_radius_   = this->declare_parameter<double>("wheel_radius",   0.082);
    resolution_     = this->declare_parameter<double>("map_resolution", 0.05);
    use_geometrical_parameters_ = this->declare_parameter<bool>("use_geometrical_parameters", true);

    int mbody = this->declare_parameter<int>("method_body",    0); 
    int mflip = this->declare_parameter<int>("method_flipper", 0); 

    method_body_    = static_cast<Method>(mbody);
    method_flipper_ = static_cast<Method>(mflip);

    
    const double default_alpha_vertical =
      body_length_ / 2.0 + flipper_length_ + wheel_radius_;
    const double default_alpha_horizontal =
      flipper_position_ + flipper_width_ / 2.0;
    const double default_z_max = body_length_ + flipper_length_;
    const double default_z_min = -default_z_max;
    const double default_eugrid_dist =
      body_length_ / 2.0 + flipper_length_ + wheel_radius_;

    convex_alpha_vertical_ = this->declare_parameter<double>(
      "convex.alpha_vertical",
      default_alpha_vertical);

    convex_alpha_horizontal_ = this->declare_parameter<double>(
      "convex.alpha_horizontal",
      default_alpha_horizontal);

    convex_eugrid_dist_ = this->declare_parameter<double>(
      "convex.eugrid_dist",
      default_eugrid_dist);

    convex_z_min_ = this->declare_parameter<double>(
      "convex.z_min",
      default_z_min);

    convex_z_max_ = this->declare_parameter<double>(
      "convex.z_max",
      default_z_max);

    convex_median_window_ = this->declare_parameter<int>(
      "convex.median_window",
      3);

    convex_median_iters_ = this->declare_parameter<int>(
      "convex.median_iters",
      50);

    if (use_geometrical_parameters_) {
      map_length_ = body_length_ + 2.0 * (flipper_length_ + wheel_radius_) + 2 * resolution_;
      map_width_  = 2 * flipper_position_ + flipper_width_ + 2 * resolution_;
    } else {
      map_length_ = this->declare_parameter<double>("map_size_x", 1.3);
      map_width_  = this->declare_parameter<double>("map_size_y", 0.6);
    }

    
    gridmap_pub_    = this->create_publisher<grid_map_msgs::msg::GridMap>("gridmap_polynomial", rclcpp::QoS(1).transient_local());
    poly_str_pub_   = this->create_publisher<std_msgs::msg::String>("polynomial", 1);
    poly_eq_pub_    = this->create_publisher<crawler_configuration_prediction::msg::Polynomial>("polynomial_equation", 1);
    test_res_pub_   = this->create_publisher<std_msgs::msg::String>("test_result", 1);
    marker_pub_     = this->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker_array", 1);
    joint_pub_      = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1);
    search_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("search_point_pose", rclcpp::QoS(1).transient_local());

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    
    sub_gridmap_ = this->create_subscription<grid_map_msgs::msg::GridMap>(
      "/grid_map", rclcpp::QoS(1).transient_local(),
      std::bind(&TerrainPolynomial::callbackGridmap, this, std::placeholders::_1));

    
    
    sub_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal_dynamic", 1,
      std::bind(&TerrainPolynomial::callbackGoal, this, std::placeholders::_1));

    sub_goal_raw_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", 1,
      std::bind(&TerrainPolynomial::callbackGoal, this, std::placeholders::_1));

    
    poly_ = std::make_shared<PolynomialFitting>();
    poly_->createFromString(
      "x_0^0*x_1^0"
      "+x_0^1+x_1^1"
      "+x_0^2+x_0^1*x_1^1+x_1^2"
      "+x_0^3+x_0^2*x_1^1+x_0^1*x_1^2+x_1^3"
      "+x_0^4+x_0^3*x_1^1+x_0^2*x_1^2+x_0^1*x_1^3+x_1^4");

    rviz_ = std::make_shared<RViz>(marker_pub_);
    rviz_->changeKinematicsModel(body_length_, flipper_position_ * 2, flipper_length_, flipper_width_);

    
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(200),
      std::bind(&TerrainPolynomial::process, this));

  }

private:
  
  enum class Method        { POLYNOMIAL = 0, LEAST_SQUARES = 1 };
  enum class ReferenceType { POLYNOMIAL = 0, ELEVATION     = 1 };

  
  void callbackGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    double yaw = tf2::getYaw(msg->pose.orientation);
    std::lock_guard<std::mutex> lock(mutex_);
    search_x_   = msg->pose.position.x;
    search_y_   = msg->pose.position.y;
    search_z_   = msg->pose.position.z;
    search_yaw_ = yaw;
    initialized_ = true;
    RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "Goal: (%.2f, %.2f, yaw=%.2f deg)",
      search_x_, search_y_, search_yaw_ * 180.0 / M_PI);
  }

  void callbackGridmap(const grid_map_msgs::msg::GridMap::SharedPtr msg)
  {
    grid_map::GridMap map;
    grid_map::GridMapRosConverter::fromMessage(*msg, map);
    std::lock_guard<std::mutex> lock(mutex_);
    global_map_     = map;
    global_frame_id_ = map.getFrameId();
    is_subscribed_gridmap_ = true;
  }

  
void process()
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!initialized_ || !is_subscribed_gridmap_) return;

  const std::string elev_layer = "elevation";

  
  const double sx   = search_x_;
  const double sy   = search_y_;
  const double sz   = search_z_;
  const double syaw = search_yaw_;

  const double half_length = 0.5 * map_length_;
  const double half_width  = 0.5 * map_width_;

  
  
  const double bounding_size = std::hypot(map_length_, map_width_);

  const grid_map::Position center(sx, sy);
  const grid_map::Length bounding_length(bounding_size, bounding_size);

  bool success = false;
  grid_map::GridMap submap = global_map_.getSubmap(center, bounding_length, success);

  if (!success) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "getSubmap failed at (%.2f, %.2f) — nav goal outside map", sx, sy);
    return;
  }

  if (!submap.exists(elev_layer)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "elevation layer not found in /grid_map");
    return;
  }

  
  
  const double c = std::cos(syaw);
  const double s_yaw = std::sin(syaw);

  Eigen::Matrix2d R_local_map;
  R_local_map <<  c,      s_yaw,
                 -s_yaw, c;

  std::vector<Eigen::Vector3d> raw_pts;
  raw_pts.reserve(submap.getSize()(0) * submap.getSize()(1));

  for (grid_map::GridMapIterator it(submap); !it.isPastEnd(); ++it) {
    grid_map::Position pos;
    if (!submap.getPosition(*it, pos)) continue;

    const float z = submap.at(elev_layer, *it);
    if (!std::isfinite(z)) continue;

    const Eigen::Vector2d p_map(pos.x(), pos.y());
    const Eigen::Vector2d p_local =
      R_local_map * (p_map - Eigen::Vector2d(sx, sy));

    
    if (std::abs(p_local.x()) > half_length) continue;
    if (std::abs(p_local.y()) > half_width)  continue;

    raw_pts.emplace_back(p_local.x(), p_local.y(), static_cast<double>(z));
  }

  if (raw_pts.size() < 10) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "Too few valid elevation points in rotated search area: %zu", raw_pts.size());
    return;
  }

  
  Eigen::MatrixXd input_points_raw(raw_pts.size(), 3);
  for (size_t i = 0; i < raw_pts.size(); ++i) {
    input_points_raw.row(static_cast<int>(i)) = raw_pts[i];
  }

  
  
  
  
  Eigen::Matrix<float, 3, Eigen::Dynamic> X(
    3, static_cast<int>(raw_pts.size()));

  for (int i = 0; i < static_cast<int>(raw_pts.size()); ++i) {
    X(0, i) = static_cast<float>(raw_pts[i].x());
    X(1, i) = static_cast<float>(raw_pts[i].y());
    X(2, i) = static_cast<float>(raw_pts[i].z());
  }

  convex_core::GridSpec gs;
  gs.res    = static_cast<float>(resolution_);
  gs.half_x = static_cast<float>(half_length);
  gs.half_y = static_cast<float>(half_width);

  convex_core::Params ap;
  ap.alpha_vertical   = static_cast<float>(convex_alpha_vertical_);
  ap.alpha_horizontal = static_cast<float>(convex_alpha_horizontal_);
  ap.d                = static_cast<float>(convex_eugrid_dist_);
  ap.median_window    = convex_median_window_;
  ap.median_iters     = convex_median_iters_;
  ap.z_min_rel        = static_cast<float>(convex_z_min_);
  ap.z_max_rel        = static_cast<float>(convex_z_max_);

  const int yaw_deg = 0;
  const convex_core::Grid2D convex_elev =
    convex_core::processOneYaw_Eigen(X, yaw_deg, gs, ap);

  auto sampleConvexElevation = [&](double x, double y, double& out_z) -> bool {
    int ix = 0;
    int iy = 0;
    if (!convex_core::worldToIndex(
          convex_elev,
          static_cast<float>(x),
          static_cast<float>(y),
          ix, iy)) {
      return false;
    }

    const float z = convex_elev.m(ix, iy);
    if (!std::isfinite(z)) return false;

    out_z = static_cast<double>(z);
    return true;
  };

  
  
  std::vector<Eigen::Vector3d> convex_pts = raw_pts;
  size_t convex_valid_count = 0;

  for (auto& p : convex_pts) {
    double z_convex = 0.0;
    if (sampleConvexElevation(p.x(), p.y(), z_convex)) {
      p.z() = z_convex;
      ++convex_valid_count;
    }
  }

  if (convex_valid_count < 10) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "Too few valid convex-envelope samples: %zu", convex_valid_count);
    return;
  }

  Eigen::MatrixXd input_points_convex(convex_pts.size(), 3);
  for (size_t i = 0; i < convex_pts.size(); ++i) {
    input_points_convex.row(static_cast<int>(i)) = convex_pts[i];
  }

  
  lock.unlock();

  if (!input_points_raw.allFinite() || !input_points_convex.allFinite()) return;

  
  trainPolynomial(input_points_convex);

  
  
  
  
  
  
  
  
  
  
  
  
  
  

  
  publishPolynomialGridmap(input_points_raw, input_points_convex);

  
  runKinematics(sx, sy, sz, syaw, input_points_convex, submap);

  rviz_->publishRegisteredMarkers(marker_pub_, "search_point");
  rviz_->resetMarkerArray();
}

  
  void trainPolynomial(const Eigen::MatrixXd& points)
  {
    size_t N = points.rows();
    Eigen::MatrixXd X = Eigen::MatrixXd::Zero(N, 2);
    Eigen::MatrixXd Y = Eigen::MatrixXd::Zero(N, 1);
    for (size_t i = 0; i < N; ++i) {
      X(i, 0) = points(i, 0);
      X(i, 1) = points(i, 1);
      Y(i, 0) = points(i, 2);
    }
    poly_->train(X, Y);

    std::vector<double> coeffs;
    std::vector<int> ox, oy;
    std::string eq = poly_->getPolynomialEquation(coeffs, ox, oy);

    poly_msg_.terms.clear();
    for (size_t i = 0; i < coeffs.size(); ++i) {
      crawler_configuration_prediction::msg::PolynomialTerm t;
      t.coefficient = coeffs[i];
      t.order_x     = ox[i];
      t.order_y     = oy[i];
      poly_msg_.terms.push_back(t);
    }
    std_msgs::msg::String sm;
    sm.data = eq;
    poly_str_pub_->publish(sm);
    poly_eq_pub_->publish(poly_msg_);

    
    double err_sum = 0, err_max = 0;
    int N_pts = static_cast<int>(points.rows());
    for (int i = 0; i < N_pts; ++i) {
      Eigen::MatrixXd in(1,2); in(0,0)=points(i,0); in(0,1)=points(i,1);
      double err = std::fabs(points(i,2) - poly_->computeOutput(in,0));
      err_sum += err;
      if (err > err_max) err_max = err;
    }
    std_msgs::msg::String res_msg;
    res_msg.data = "max error: " + std::to_string(err_max)
                 + ", average error: " + std::to_string(err_sum / static_cast<double>(N_pts));
    test_res_pub_->publish(res_msg);
  }

  
  void publishPolynomialGridmap(const Eigen::MatrixXd& input_points_raw,
                                const Eigen::MatrixXd& input_points_convex)
  {
    grid_map::GridMap gm({
      "elevation_raw",
      "elevation_convexhull",
      "elevation_polynomial"
    });

    gm.setFrameId("search_point");
    gm.setGeometry(
      grid_map::Length(map_length_, map_width_),
      resolution_,
      grid_map::Position(0.0, 0.0));

    
    gm.setTimestamp(0);

    auto nearestZ = [](const Eigen::MatrixXd& points, double x, double y) -> float {
      double best = std::numeric_limits<double>::max();
      float z_nn = std::numeric_limits<float>::quiet_NaN();

      for (int r = 0; r < points.rows(); ++r) {
        const double dx = points(r, 0) - x;
        const double dy = points(r, 1) - y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best) {
          best = d2;
          z_nn = static_cast<float>(points(r, 2));
        }
      }
      return z_nn;
    };

    for (grid_map::GridMapIterator it(gm); !it.isPastEnd(); ++it) {
      grid_map::Position pos;
      if (!gm.getPosition(*it, pos)) continue;

      const double x = pos.x();
      const double y = pos.y();

      gm.at("elevation_raw", *it) = nearestZ(input_points_raw, x, y);
      gm.at("elevation_convexhull", *it) = nearestZ(input_points_convex, x, y);

      Eigen::MatrixXd in(1, 2);
      in(0, 0) = x;
      in(0, 1) = y;
      const double z_poly = poly_->computeOutput(in, 0);
      gm.at("elevation_polynomial", *it) =
        std::isfinite(z_poly)
          ? static_cast<float>(z_poly)
          : std::numeric_limits<float>::quiet_NaN();
    }

    auto gmsg = grid_map::GridMapRosConverter::toMessage(gm);
    gridmap_pub_->publish(*gmsg);
  }

  
  double evalPoly(double x, double y) const {
    double z = 0;
    for (const auto& t : poly_msg_.terms)
      z += t.coefficient * std::pow(x, t.order_x) * std::pow(y, t.order_y);
    return z;
  }
  double getCoeff(int ox, int oy) const {
    for (const auto& t : poly_msg_.terms)
      if (t.order_x == ox && t.order_y == oy) return t.coefficient;
    return 0.0;
  }
  void gradient(double x, double y, double& gx, double& gy) const {
    gx = gy = 0;
    for (const auto& t : poly_msg_.terms) {
      if (t.order_x > 0) gx += t.coefficient * t.order_x * std::pow(x, t.order_x-1) * std::pow(y, t.order_y);
      if (t.order_y > 0) gy += t.coefficient * t.order_y * std::pow(x, t.order_x) * std::pow(y, t.order_y-1);
    }
  }

  
  bool lsqPlane(const Eigen::MatrixXd& pts, double& a, double& b, double& c,
                bool through_origin = false)
  {
    if (pts.rows() < 2) return false;
    Eigen::VectorXd X = pts.col(0), Y = pts.col(1), Z = pts.col(2);
    int N = pts.rows();
    if (through_origin) {
      Eigen::MatrixXd A(N, 2);
      A.col(0) = X; A.col(1) = Y;
      Eigen::Vector2d cf = (A.transpose() * A).ldlt().solve(A.transpose() * Z);
      a = cf(0); b = cf(1); c = 0; return true;
    }
    Eigen::MatrixXd A(N, 3);
    A.col(0) = X; A.col(1) = Y; A.col(2) = Eigen::VectorXd::Ones(N);
    Eigen::Vector3d cf = A.colPivHouseholderQr().solve(Z);
    a = cf(0); b = cf(1); c = cf(2); return true;
  }

  
  Eigen::MatrixXd filterBox(const Eigen::MatrixXd& pts,
                             double x0, double x1, double y0, double y1)
  {
    std::vector<Eigen::Vector3d> v;
    for (int i = 0; i < pts.rows(); ++i)
      if (pts(i,0) >= x0 && pts(i,0) <= x1 && pts(i,1) >= y0 && pts(i,1) <= y1)
        v.emplace_back(pts(i,0), pts(i,1), pts(i,2));
    Eigen::MatrixXd r(v.size(), 3);
    for (size_t i = 0; i < v.size(); ++i) r.row(i) = v[i];
    return r;
  }

  
void publishTF(
    const std::string& parent,
    const std::string& child,
    double x, double y, double z,
    double roll, double pitch, double yaw)
{
    geometry_msgs::msg::TransformStamped tf;

    
    tf.header.stamp = this->now();

    tf.header.frame_id = parent;
    tf.child_frame_id  = child;

    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.translation.z = z;

    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();

    tf.transform.rotation = tf2::toMsg(q);

    tf_broadcaster_->sendTransform(tf);
}

  void publishTFeigen(const std::string& parent, const std::string& child,
                      const Eigen::Matrix4d& T)
  {
    Eigen::Vector3d t   = T.block<3,1>(0,3);
    Eigen::Quaterniond q(T.block<3,3>(0,0));
    q.normalize();
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp    = this->now();
    tf.header.frame_id = parent;
    tf.child_frame_id  = child;
    tf.transform.translation.x = t.x();
    tf.transform.translation.y = t.y();
    tf.transform.translation.z = t.z();
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf);
  }

  Eigen::Matrix4d makeTransform(double x, double y, double z,
                                double roll, double pitch, double yaw)
  {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3,3>(0,0) = (Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX())).toRotationMatrix();
    T.block<3,1>(0,3) = Eigen::Vector3d(x, y, z);
    return T;
  }

  
  
  
  
  void publishBodyPose(double z_contact, double roll, double pitch,
                       const tf2::Vector3& base_offset)
  {
    tf2::Quaternion q;
    q.setRPY(roll, pitch, 0.0);
    tf2::Vector3 p = tf2::Matrix3x3(q) * base_offset + tf2::Vector3(0, 0, z_contact);
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp    = this->now();
    ps.header.frame_id = "search_point";
    ps.pose.position.x = p.x();
    ps.pose.position.y = p.y();
    ps.pose.position.z = p.z();
    ps.pose.orientation.x = q.x();
    ps.pose.orientation.y = q.y();
    ps.pose.orientation.z = q.z();
    ps.pose.orientation.w = q.w();
    search_pose_pub_->publish(ps);
  }

  
  void publishJoints(double fl, double fr, double bl, double br)
  {
    sensor_msgs::msg::JointState js;
    js.header.stamp = this->now();
    js.name     = {"joint_left_front", "joint_right_front", "joint_left_rear", "joint_right_rear"};
    js.position = {fl, fr, bl, br};
    joint_pub_->publish(js);
  }

  
  void runKinematics(double sx, double sy, double sz, double syaw,
                     const Eigen::MatrixXd& input_points,
                     const grid_map::GridMap& terrain_submap)
  {
    
    
    
    (void)sx; (void)sy; (void)sz; (void)syaw;

    
    double dz_dx, dz_dy, z_contact;
    if (method_body_ == Method::POLYNOMIAL) {
      dz_dx    = getCoeff(1, 0);
      dz_dy    = getCoeff(0, 1);
      z_contact = getCoeff(0, 0);
    } else {
      double a, b, c;
      Eigen::MatrixXd body_pts = filterBox(input_points,
        -body_length_ / 2, body_length_ / 2,
        -flipper_position_, flipper_position_);
      if (!lsqPlane(body_pts, a, b, c, false)) return;
      dz_dx = a; dz_dy = b; z_contact = c;
    }

double pitch_body = -std::atan2(dz_dx, 1.0);
double roll_body  =  std::atan2(dz_dy, 1.0);

double gradient_angle =
    std::atan2(
        std::sqrt(dz_dx * dz_dx + dz_dy * dz_dy),
        1.0);

tf2::Vector3 normal(dz_dx, dz_dy, 1.0);
normal.normalize();

double offset_z =
    wheel_radius_ / std::cos(gradient_angle);

tf2::Vector3 offset =
    normal * offset_z;





publishTF(
    "search_point",
    "body_center_contact_point",
    0.0,
    0.0,
    z_contact,
    roll_body,
    pitch_body,
    0.0);






publishTF(
    "body_center_contact_point",
    "base_link_search_point_local",
    offset.x(),
    offset.y(),
    offset.z(),
    0.0,
    0.0,
    0.0);






tf2::Quaternion q_body;
q_body.setRPY(
    roll_body,
    pitch_body,
    0.0);

tf2::Vector3 offset_search =
    tf2::Matrix3x3(q_body) * offset;

tf2::Vector3 base_position =
    tf2::Vector3(
        0.0,
        0.0,
        z_contact)
    + offset_search;

publishTF(
    "search_point",
    "base_link_search_point",
    base_position.x(),
    base_position.y(),
    base_position.z(),
    roll_body,
    pitch_body,
    0.0);

    
    double fl, fr, bl, br;
    if (method_flipper_ == Method::POLYNOMIAL) {
      double cx = std::cos(pitch_body);
      double fl_x =  (body_length_/2 + flipper_length_/2) * cx;
      double bl_x = -(body_length_/2 + flipper_length_/2) * cx;
      double gx_fl, gy_fl, gx_fr, gy_fr, gx_bl, gy_bl, gx_br, gy_br;
      gradient( fl_x,  flipper_position_, gx_fl, gy_fl);
      gradient( fl_x, -flipper_position_, gx_fr, gy_fr);
      gradient( bl_x,  flipper_position_, gx_bl, gy_bl);
      gradient( bl_x, -flipper_position_, gx_br, gy_br);
      fl =  std::atan2(gx_fl, 1.0) + pitch_body;
      fr =  std::atan2(gx_fr, 1.0) + pitch_body;
      bl = -std::atan2(gx_bl, 1.0) - pitch_body;
      br = -std::atan2(gx_br, 1.0) - pitch_body;
    } else {
      
      
      
      
      
      Eigen::Matrix4d T_world_robot =
          makeTransform(0, 0, z_contact, roll_body, pitch_body, 0) *
          makeTransform(normal.x() * offset_z, normal.y() * offset_z, normal.z() * offset_z,
                        0, 0, 0);

      auto fitFlipper = [&](const std::string& name, double ox, double oy,
                            bool is_front) -> double {
        Eigen::Matrix4d T_world_flipper = T_world_robot * makeTransform(ox, oy, 0, 0, 0, 0);
        publishTFeigen("search_point", name, T_world_flipper);

        Eigen::Matrix4d T_inv = T_world_flipper.inverse();
        Eigen::MatrixXd local(input_points.rows(), 3);
        for (int i = 0; i < input_points.rows(); ++i) {
          Eigen::Vector4d p(input_points(i,0), input_points(i,1), input_points(i,2), 1.0);
          Eigen::Vector4d lp = T_inv * p;
          local.row(i) << lp.x(), lp.y(), lp.z();
        }

        double max_x = is_front ? flipper_length_ + wheel_radius_ : wheel_radius_;
        double min_x = is_front ? -wheel_radius_ : -(flipper_length_ + wheel_radius_);
        Eigen::MatrixXd fp = filterBox(local, min_x, max_x,
                                       -flipper_width_ * 2, flipper_width_ * 2);
        if (fp.rows() < 2) {
          RCLCPP_WARN(this->get_logger(), "%s: not enough points for fitting, points_num %ld",
                      name.c_str(), static_cast<long>(fp.rows()));
          return 0.0;
        }
        fp.col(2).array() += wheel_radius_;
        double a, b, c;
        lsqPlane(fp, a, b, c, true);
        return is_front ? std::atan2(a, 1.0) : std::atan2(-a, 1.0);
      };
      fl = fitFlipper("flipper_front_left",   body_length_/2,  flipper_position_, true);
      fr = fitFlipper("flipper_front_right",  body_length_/2, -flipper_position_, true);
      bl = fitFlipper("flipper_back_left",   -body_length_/2,  flipper_position_, false);
      br = fitFlipper("flipper_back_right",  -body_length_/2, -flipper_position_, false);
    }

    RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "pitch=%.1f° roll=%.1f° fl=%.1f° fr=%.1f° bl=%.1f° br=%.1f°",
      pitch_body*180/M_PI, roll_body*180/M_PI,
      fl*180/M_PI, fr*180/M_PI, bl*180/M_PI, br*180/M_PI);

    publishJoints(fl, fr, bl, br);
    publishBodyPose(z_contact, roll_body, pitch_body,
                    tf2::Vector3(normal.x() * offset_z, normal.y() * offset_z, normal.z() * offset_z));


visualization_msgs::msg::MarkerArray arrows;

const double arrow_length = 0.2;

rviz_->addArrowMarker(
    arrows,
    tf2::Vector3(
        0.0,
        0.0,
        z_contact),
    tf2::Vector3(
        arrow_length,
        0.0,
        z_contact + arrow_length * dz_dx),
    "gradient_vector",
    0,
    1.0, 0.0, 0.0, 1.0,
    "search_point");

rviz_->registerMarkerArray(arrows);

    
    
    {
      const double ax =  body_length_/2.0 + flipper_length_/2.0;
      const double hz =  flipper_length_/2.0;
      visualization_msgs::msg::MarkerArray flipper_arrows;
      rviz_->addArrowMarker(flipper_arrows,
        tf2::Vector3( ax,  flipper_position_, 0.0),
        tf2::Vector3( ax,  flipper_position_, std::sin(fl)*hz),
        "flipper_gradient_vector", 0, 0.0, 1.0, 0.0, 1.0, "search_point");
      rviz_->addArrowMarker(flipper_arrows,
        tf2::Vector3( ax, -flipper_position_, 0.0),
        tf2::Vector3( ax, -flipper_position_, std::sin(fr)*hz),
        "flipper_gradient_vector", 1, 0.0, 1.0, 0.0, 1.0, "search_point");
      rviz_->addArrowMarker(flipper_arrows,
        tf2::Vector3(-ax,  flipper_position_, 0.0),
        tf2::Vector3(-ax,  flipper_position_, std::sin(bl)*hz),
        "flipper_gradient_vector", 2, 0.0, 1.0, 0.0, 1.0, "search_point");
      rviz_->addArrowMarker(flipper_arrows,
        tf2::Vector3(-ax, -flipper_position_, 0.0),
        tf2::Vector3(-ax, -flipper_position_, std::sin(br)*hz),
        "flipper_gradient_vector", 3, 0.0, 1.0, 0.0, 1.0, "search_point");
      rviz_->registerMarkerArray(flipper_arrows);
    }

    
    geometry_msgs::msg::Pose body_pose;
    body_pose.position.x = body_pose.position.y = body_pose.position.z = 0;
    body_pose.orientation.x = body_pose.orientation.y = body_pose.orientation.z = 0;
    body_pose.orientation.w = 1;
    rviz_->publishKinematicsModel(body_pose, fl, fr, bl, br);

    (void)terrain_submap;
  }

  
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr                          gridmap_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr                                poly_str_pub_;
  rclcpp::Publisher<crawler_configuration_prediction::msg::Polynomial>::SharedPtr  poly_eq_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr                                test_res_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr                         joint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr                      search_pose_pub_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr                       sub_gridmap_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr                   sub_goal_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr                   sub_goal_raw_;
  rclcpp::TimerBase::SharedPtr                                            timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster>                         tf_broadcaster_;

  std::shared_ptr<RViz> rviz_;
  std::shared_ptr<PolynomialFitting> poly_;
  crawler_configuration_prediction::msg::Polynomial poly_msg_;

  grid_map::GridMap global_map_;
  std::string       global_frame_id_;
  std::mutex        mutex_;
  bool              initialized_;
  bool              is_subscribed_gridmap_;

  double search_x_ = 0, search_y_ = 0, search_z_ = 0, search_yaw_ = 0;

  double body_length_, body_width_, body_gap_, body_thickness_;
  double flipper_position_, flipper_length_, flipper_width_, wheel_radius_;
  double resolution_, map_length_, map_width_;
  bool   use_geometrical_parameters_;

  
  double convex_alpha_vertical_ = 0.0;
  double convex_alpha_horizontal_ = 0.0;
  double convex_eugrid_dist_ = 0.0;
  double convex_z_min_ = 0.0;
  double convex_z_max_ = 0.0;
  int convex_median_window_ = 3;
  int convex_median_iters_ = 50;

  ReferenceType reference_type_;
  Method        method_body_;
  Method        method_flipper_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TerrainPolynomial>());
  rclcpp::shutdown();
  return 0;
}
