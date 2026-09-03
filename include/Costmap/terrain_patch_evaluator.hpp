#pragma once

#include "Costmap/terrain_patch_types.hpp"

#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <limits>
#include <unordered_map>
#include <sstream>
#include <cmath>
#include <atomic>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_core/TypeDefs.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>

#include <grid_map_msgs/msg/grid_map.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "Regression/PolynomialFitting.h"
#include <crawler_configuration_prediction/msg/polynomial.hpp>

#include "ConvexHull/convex_core.hpp"


class TerrainPatchEvaluator
{
public:
  using PointT = pcl::PointXYZ;

  enum class Method { POLYNOMIAL, LEAST_SQUARES };
  enum class ReferenceType { POLYNOMIAL, ELEVATION };

  struct RobotGeometry {
    double body_length{0.45};
    double body_width{0.45};
    double body_gap{0.244};
    double body_thickness{0.1};
    double flipper_length{0.29};
    double flipper_position{0.225};
    double flipper_width{0.025};
    double wheel_radius{0.082};
  };

  struct PatchWindow {
    double map_length{0.673};
    double map_width{0.3275};
    double map_resolution{0.05};
  };

  struct ConvexParams {
    double alpha_vertical{0.597};
    double alpha_horizontal{0.2375};
    double z_min{-0.597};
    double z_max{ 0.597};
    int    median_window{3};
    int    median_iters{50};
    double eugrid_dist{0.45};
  };

  // ---------------- Debug ----------------
  struct DebugPose {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    bool enable{true};
  };

  void enableDebugSlot(const std::string& slot_id,
                       rclcpp::Node::SharedPtr node,
                       const std::string& topic);

  void disableDebugSlot(const std::string& slot_id);
  void clearAllDebugSlots();

  void setDebugPoses(const std::vector<DebugPose>& poses) { dbg_poses_ = poses; }
  void setDebugEnable(bool en) { dbg_enable_ = en; }
  void setDebugOnce(bool once) { dbg_once_ = once; }
  void resetDebugOnceFlags();

  void publishDebug(const std::string& slot_id,
                    const Pose2D& pose,
                    const PatchResult& r,
                    const grid_map::GridMap& submap) const;

  void setForcedDebugSlot(const std::string& slot_id, bool enable);
  void setDebugActive(bool a) { debug_active_.store(a); }
  bool debugActive() const { return debug_active_.load(); }
  bool shouldDebugHit(const Pose2D& pose, std::string* slot_id_out) const;
  // ------------------------------------------------------------------

  TerrainPatchEvaluator();

  void setRobotGeometry(const RobotGeometry& g);
  void setFlipperAwareContactRatio(bool enabled)
  {
    use_flipper_aware_contact_ratio_ = enabled;
  }
  void setPatchWindow(const PatchWindow& w);
  void setMethods(ReferenceType ref, Method body, Method flipper);
  void setPolynomialStructure(const std::string& poly_str);

  void setInputMap(const grid_map::GridMap& map, const std::string& height_layer);
  bool ready() const;

  PatchResult evaluate(const Pose2D& pose) const;
  std::unique_ptr<TerrainPatchEvaluator> clone() const;

  void setCaptureConvexEnvelope(bool enabled) { capture_convex_envelope_ = enabled; }

  ConvexParams convex_;

  bool setConvexParams(const ConvexParams& params);

  bool buildElevationByConvexPipeline(grid_map::GridMap& map,
                                       const std::string& src_layer,
                                       const std::string& dst_layer) const;

  bool trainPolynomial(const Eigen::MatrixXd& points_local,
                       std::vector<double>& coeffs,
                       std::vector<int>& order_x,
                       std::vector<int>& order_y,
                       std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& out_terms) const;

  static double getCoefficient(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                               int order_x, int order_y);

  static void gradientFromPoint(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                                double x, double y,
                                double& gradient_x, double& gradient_y);

  static bool calculateLeastSquaresFit(const Eigen::MatrixXd& inputPoints,
                                       double& a, double& b, double& c,
                                       bool through_origin);

  static Eigen::MatrixXd ContactTestPoints(double length, double width,
                                           double radius, double resolution);

  static Eigen::Matrix4d createTransform(double x, double y, double z,
                                         double roll, double pitch, double yaw);

  static Eigen::MatrixXd coordinateTransform(const Eigen::MatrixXd& points,
                                             const Eigen::Matrix4d& T);

  static Eigen::MatrixXd TransformPointsFast(const Eigen::MatrixXd& points,
                                             double x, double y, double z,
                                             double roll, double pitch, double yaw);

  static Eigen::MatrixXd filterPointsInRange(const Eigen::MatrixXd& points,
                                             double min_x, double max_x,
                                             double min_y, double max_y);

  double processFlipperSampling(const Eigen::Matrix4d& T_world_robot,
                                const Eigen::MatrixXd& inputPoints_local,
                                double offset_x, double offset_y,
                                bool is_front) const;

  void verificationTerrainContact(const Eigen::MatrixXd& robot_points_base,
                                  const Eigen::Matrix4d& T_map_base_link,
                                  const grid_map::GridMap& terrain_submap,
                                  double min_contact_height,
                                  double max_contact_height,
                                  PatchResult& io) const;

  static inline bool medianFillOnce(grid_map::Matrix& m, int window_size)
  {
    const int half = window_size / 2;
    const int R = m.rows();
    const int C = m.cols();

    grid_map::Matrix out = m;
    bool changed = false;

    std::vector<float> buf;
    buf.reserve((size_t)window_size * (size_t)window_size);

    for (int i = 0; i < R; ++i) {
      for (int j = 0; j < C; ++j) {
        if (std::isfinite(m(i,j))) continue;

        buf.clear();
        for (int di = -half; di <= half; ++di) {
          for (int dj = -half; dj <= half; ++dj) {
            const int ni = i + di;
            const int nj = j + dj;
            if (ni < 0 || ni >= R || nj < 0 || nj >= C) continue;

            const float v = m(ni,nj);
            if (std::isfinite(v)) buf.push_back(v);
          }
        }

        if (!buf.empty()) {
          auto mid = buf.begin() + (buf.size() / 2);
          std::nth_element(buf.begin(), mid, buf.end());
          out(i,j) = *mid;
          changed = true;
        }
      }
    }

    m = out;
    return changed;
  }

  static inline void medianFillNaN(grid_map::Matrix& m, int window_size, int max_iters)
  {
    const int half = window_size / 2;
    const int R = (int)m.rows();
    const int C = (int)m.cols();

    for (int it = 0; it < max_iters; ++it) {
      bool changed = false;
      grid_map::Matrix out = m;

      std::vector<float> buf;
      buf.reserve((size_t)window_size * (size_t)window_size);

      for (int i = 0; i < R; ++i) {
        for (int j = 0; j < C; ++j) {
          if (std::isfinite(m(i,j))) continue;

          buf.clear();
          for (int di = -half; di <= half; ++di) {
            for (int dj = -half; dj <= half; ++dj) {
              const int ni = i + di;
              const int nj = j + dj;
              if (ni < 0 || ni >= R || nj < 0 || nj >= C) continue;
              const float v = m(ni,nj);
              if (std::isfinite(v)) buf.push_back(v);
            }
          }
          if (!buf.empty()) {
            auto mid = buf.begin() + (buf.size()/2);
            std::nth_element(buf.begin(), mid, buf.end());
            out(i,j) = *mid;
            changed = true;
          }
        }
      }

      m.swap(out);
      if (!changed) break;
    }
  }

  static inline void meanFillNaN(grid_map::Matrix& m, int window_size, int max_iters)
  {
    const int half = window_size / 2;
    const int R = static_cast<int>(m.rows());
    const int C = static_cast<int>(m.cols());

    for (int it = 0; it < max_iters; ++it) {
      bool changed = false;
      grid_map::Matrix out = m;

      for (int i = 0; i < R; ++i) {
        for (int j = 0; j < C; ++j) {
          if (std::isfinite(m(i, j))) continue;

          double sum = 0.0;
          int cnt = 0;

          for (int di = -half; di <= half; ++di) {
            for (int dj = -half; dj <= half; ++dj) {
              const int ni = i + di;
              const int nj = j + dj;
              if (ni < 0 || ni >= R || nj < 0 || nj >= C) continue;

              const float v = m(ni, nj);
              if (std::isfinite(v)) {
                sum += v;
                cnt++;
              }
            }
          }

          if (cnt > 0) {
            out(i, j) = static_cast<float>(sum / cnt);
            changed = true;
          }
        }
      }

      m.swap(out);
      if (!changed) break;
    }
  }

  pcl::PointCloud<PointT>::Ptr gridmapToCloud(grid_map::GridMap& map,
                                              const std::string& layer) const;

  std::vector<pcl::PointCloud<PointT>::Ptr> splitStripesX(pcl::PointCloud<PointT>::Ptr cloud,
                                                          double width) const;

private:
  RobotGeometry geom_;
  PatchWindow window_;
  bool use_flipper_aware_contact_ratio_{false};
  bool capture_convex_envelope_{false};

  ReferenceType reference_type_{ReferenceType::ELEVATION};
  Method method_body_{Method::POLYNOMIAL};
  Method method_flipper_{Method::POLYNOMIAL};

  mutable std::mutex map_mutex_;
  grid_map::GridMap map_;

  struct DebugPatchSpec {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    std::string src_layer{"elevation"};
    std::string out_layer{"elevation_convex"};
    bool enable{true};
    double xy_quant{0.05};
    double yaw_quant{5.0 * M_PI / 180.0};
  };

  struct DebugPubSet {
    DebugPatchSpec spec;
    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr submap_pub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
    rclcpp::Time last_used;
  };

  struct DebugSlot {
    bool enabled{false};
    std::string topic_base;

    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr submap_pub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

    bool fired_once{false};
  };

  // forced debug (animation)
  mutable std::mutex forced_dbg_mtx_;
  bool forced_debug_enabled_{false};
  std::string forced_slot_id_;
  std::atomic<bool> debug_active_{false};

  mutable std::mutex dbg_mtx_;
  mutable std::unordered_map<std::string, DebugPubSet> dbg_pubs_;

  std::string height_layer_{"elevation"};
  bool has_map_{false};

  std::shared_ptr<PolynomialFitting> polyFitt_;
  std::string poly_structure_;

  mutable std::mutex debug_mutex_;
  std::unordered_map<std::string, DebugSlot> debug_slots_;

  bool dbg_enable_{false};
  bool dbg_once_{true};
  std::vector<DebugPose> dbg_poses_;

  double dbg_tol_xy_{1e-3};
  double dbg_tol_yaw_{1e-3};

  void publishKinematicsModel(const geometry_msgs::msg::Pose& pose,
                             double joint_front_left_, double joint_front_right_,
                             double joint_back_left_, double joint_back_right_,
                             visualization_msgs::msg::MarkerArray& marker_array,
                             const std::string &frame_id) const;

  visualization_msgs::msg::Marker createWheelMarker(
        const tf2::Vector3& pos,
        const tf2::Quaternion& wheel_orient,
        const std::string& ns,
        const double& thickness,
        int id,
        const std::string & frame_id) const;

  visualization_msgs::msg::Marker createConnectorBox(
        const tf2::Vector3& p1,
        const tf2::Vector3& p2,
        const std::string& ns,
        int id,
        double thickness,
        double height,
        const tf2::Quaternion& base_quat,
        const std::string & frame_id) const;

  void addWheelSet(
        visualization_msgs::msg::MarkerArray& marker_array,
        const tf2::Vector3& front_pos,
        const tf2::Vector3& back_pos,
        const tf2::Quaternion& wheel_orient,
        const tf2::Quaternion& robot_quat,
        const double& thickness,
        int base_id,
        const std::string & frame_id
        ) const;

  void setMarkerColor(visualization_msgs::msg::Marker& marker, float r, float g, float b, float a) const;
  void drawLine(visualization_msgs::msg::Marker& marker, const tf2::Vector3& start, const tf2::Vector3& end) const;

  double getHeightFromPoint(const std::vector<crawler_configuration_prediction::msg::PolynomialTerm>& terms,
                              double x, double y) const;
};
