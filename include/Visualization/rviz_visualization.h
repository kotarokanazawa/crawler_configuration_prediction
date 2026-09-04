#pragma once
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>
#include <cmath>

class RViz_visualization {
public:
  using Marker      = visualization_msgs::msg::Marker;
  using MarkerArray = visualization_msgs::msg::MarkerArray;
  using MarkerPub   = rclcpp::Publisher<MarkerArray>::SharedPtr;

  explicit RViz_visualization(MarkerPub pub) : pub_(pub) {}

  void changeKinematicsModel(double body_length, double body_width,
                             double flipper_length, double flipper_width)
  {
    body_length_    = body_length;
    body_width_     = body_width;
    flipper_length_ = flipper_length;
    flipper_width_  = flipper_width;
  }

  void publishKinematicsModel(const geometry_msgs::msg::Pose& pose,
                              double fl, double fr, double bl, double br);

  void registerMarkerArray(const MarkerArray& ma) {
    registered_.insert(registered_.end(), ma.markers.begin(), ma.markers.end());
  }
  void resetMarkerArray() { registered_.clear(); }

  void publishRegisteredMarkers(MarkerPub pub, const std::string& frame_id = "map") {
    MarkerArray ma;
    auto stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    for (auto m : registered_) {
      m.header.stamp    = stamp;
      m.header.frame_id = frame_id;
      ma.markers.push_back(m);
    }
    pub->publish(ma);
  }

  static void setMarkerColor(Marker& m, float r, float g, float b, float a);
  static void drawLine(Marker& m, const tf2::Vector3& a, const tf2::Vector3& b);

  void addMarkerPoints(MarkerArray& ma, tf2::Vector3 pos, const std::string& ns,
                       int id, float r, float g, float b);
  void addMarkerPointsframeid(MarkerArray& ma, tf2::Vector3 pos, const std::string& ns,
                              int id, float r, float g, float b, const std::string& frame_id);
  void addArrowMarker(MarkerArray& ma, const tf2::Vector3& start, const tf2::Vector3& end,
                      const std::string& ns, int id,
                      float r, float g, float b, float a,
                      const std::string& frame_id = "map");

  Marker createWheelMarker(const tf2::Vector3& pos, const tf2::Quaternion& orient,
                           const std::string& ns, double thickness, int id);
  Marker createConnectorBox(const tf2::Vector3& p1, const tf2::Vector3& p2,
                            const std::string& ns, int id,
                            double thickness, double height,
                            const tf2::Quaternion& base_quat);
  void addWheelSet(MarkerArray& ma,
                   const tf2::Vector3& front_pos, const tf2::Vector3& back_pos,
                   const tf2::Quaternion& wheel_orient, const tf2::Quaternion& robot_quat,
                   double thickness, int base_id);

private:
  MarkerPub pub_;
  std::vector<Marker> registered_;

  double body_length_    = 0.45;
  double body_width_     = 0.45;
  double body_gap_       = 0.244;
  double body_thickness_ = 0.1;
  double flipper_length_ = 0.29;
  double flipper_width_  = 0.025;
  double wheel_radius_   = 0.082;
};

using RViz = RViz_visualization;
