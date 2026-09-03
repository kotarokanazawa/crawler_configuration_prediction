#include "Visualization/rviz_visualization.h"

static rclcpp::Duration dur(double s) {
  return rclcpp::Duration::from_seconds(s);
}

void RViz_visualization::setMarkerColor(Marker& m, float r, float g, float b, float a) {
  m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = a;
}

void RViz_visualization::drawLine(Marker& m, const tf2::Vector3& a, const tf2::Vector3& b) {
  geometry_msgs::msg::Point p1, p2;
  p1.x = a.x(); p1.y = a.y(); p1.z = a.z();
  p2.x = b.x(); p2.y = b.y(); p2.z = b.z();
  m.points.push_back(p1);
  m.points.push_back(p2);
}

void RViz_visualization::addMarkerPoints(MarkerArray& ma, tf2::Vector3 pos,
                                         const std::string& ns, int id,
                                         float r, float g, float b) {
  Marker m;
  m.header.frame_id = "base_link_search_point";
  m.header.stamp    =rclcpp::Time(0, 0, RCL_ROS_TIME);
  m.ns = ns; m.id = id;
  m.type   = Marker::SPHERE;
  m.action = Marker::ADD;
  m.pose.position.x = pos.x();
  m.pose.position.y = pos.y();
  m.pose.position.z = pos.z();
  m.scale.x = m.scale.y = m.scale.z = 0.02;
  setMarkerColor(m, r, g, b, 1.0);
  m.lifetime = dur(0.0);
  ma.markers.push_back(m);
}

void RViz_visualization::addMarkerPointsframeid(
    MarkerArray& ma,
    tf2::Vector3 pos,
    const std::string& ns,
    int id,
    float r, float g, float b,
    const std::string& frame_id)
{
    Marker m;

    m.header.frame_id = frame_id;
    m.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);

    m.ns = ns;
    m.id = id;

    m.type = Marker::SPHERE;
    m.action = Marker::ADD;

    m.pose.position.x = pos.x();
    m.pose.position.y = pos.y();
    m.pose.position.z = pos.z();

    m.pose.orientation.x = 0.0;
    m.pose.orientation.y = 0.0;
    m.pose.orientation.z = 0.0;
    m.pose.orientation.w = 1.0;

    m.scale.x = 0.02;
    m.scale.y = 0.02;
    m.scale.z = 0.02;

    setMarkerColor(m, r, g, b, 1.0);

    m.lifetime = rclcpp::Duration(0, 0);

    ma.markers.push_back(m);
}

void RViz_visualization::addArrowMarker(MarkerArray& ma,
                                        const tf2::Vector3& start,
                                        const tf2::Vector3& end,
                                        const std::string& ns, int id,
                                        float r, float g, float b, float a,
                                        const std::string& frame_id) {
  Marker m;
  m.header.frame_id = frame_id;
  m.header.stamp    =rclcpp::Time(0, 0, RCL_ROS_TIME);
  m.ns = ns; m.id = id;
  m.type   = Marker::ARROW;
  m.action = Marker::ADD;
  geometry_msgs::msg::Point ps, pe;
  ps.x = start.x(); ps.y = start.y(); ps.z = start.z();
  pe.x = end.x();   pe.y = end.y();   pe.z = end.z();
  m.points.push_back(ps);
  m.points.push_back(pe);
  m.scale.x = 0.02; m.scale.y = 0.04; m.scale.z = 0.1;
  setMarkerColor(m, r, g, b, a);
  m.lifetime = dur(0.0);
  ma.markers.push_back(m);
}

RViz_visualization::Marker RViz_visualization::createWheelMarker(
    const tf2::Vector3& pos, const tf2::Quaternion& orient,
    const std::string& ns, double thickness, int id)
{
  Marker m;
  m.header.frame_id = "base_link_search_point";
  m.header.stamp    =rclcpp::Time(0, 0, RCL_ROS_TIME);
  m.ns = ns; m.id = id;
  m.type   = Marker::CYLINDER;
  m.action = Marker::ADD;
  m.pose.position.x = pos.x();
  m.pose.position.y = pos.y();
  m.pose.position.z = pos.z();
  m.pose.orientation = tf2::toMsg(orient);
  m.scale.x = wheel_radius_ * 2;
  m.scale.y = wheel_radius_ * 2;
  m.scale.z = thickness;
  setMarkerColor(m, 0.6f, 0.6f, 0.6f, 1.0f);
  m.lifetime = dur(0.0);
  return m;
}

RViz_visualization::Marker RViz_visualization::createConnectorBox(
    const tf2::Vector3& p1, const tf2::Vector3& p2,
    const std::string& ns, int id,
    double thickness, double height,
    const tf2::Quaternion& )
{
  Marker m;
  m.header.frame_id = "base_link_search_point";
  m.header.stamp    =rclcpp::Time(0, 0, RCL_ROS_TIME);
  m.ns = ns; m.id = id;
  m.type   = Marker::CUBE;
  m.action = Marker::ADD;
  tf2::Vector3 mid = (p1 + p2) * 0.5;
  m.pose.position.x = mid.x();
  m.pose.position.y = mid.y();
  m.pose.position.z = mid.z();
  tf2::Vector3 dir = p1 - p2;
  double pitch = std::atan2(dir.z(), dir.x());
  tf2::Quaternion q;
  q.setRPY(0.0, -pitch, 0.0);
  m.pose.orientation = tf2::toMsg(q);
  m.scale.x = dir.length();
  m.scale.y = thickness;
  m.scale.z = height;
  setMarkerColor(m, 0.6f, 0.6f, 0.6f, 1.0f);
  m.lifetime = dur(0.0);
  return m;
}

void RViz_visualization::addWheelSet(MarkerArray& ma,
                                     const tf2::Vector3& front_pos,
                                     const tf2::Vector3& back_pos,
                                     const tf2::Quaternion& wheel_orient,
                                     const tf2::Quaternion& robot_quat,
                                     double thickness, int base_id)
{
  ma.markers.push_back(createWheelMarker(front_pos, wheel_orient, "wheel_set", thickness, base_id + 0));
  ma.markers.push_back(createWheelMarker(back_pos,  wheel_orient, "wheel_set", thickness, base_id + 1));
  ma.markers.push_back(createConnectorBox(front_pos, back_pos, "wheel_set", base_id + 2,
                                          thickness, wheel_radius_ * 2, robot_quat));
}

void RViz_visualization::publishKinematicsModel(const geometry_msgs::msg::Pose& pose,
                                                double fl, double fr, double bl, double br)
{
  MarkerArray ma;
  tf2::Quaternion quat(pose.orientation.x, pose.orientation.y,
                       pose.orientation.z, pose.orientation.w);
  tf2::Matrix3x3 mat(quat);

  
 tf2::Vector3 pos_com(0, 0, 0); 
  auto body_corner = [&](double sx, double sy) {
    return pos_com + mat * tf2::Vector3(sx * body_length_ / 2, sy * body_width_ / 2, 0);
  };
  tf2::Vector3 bfl = body_corner( 1,  1);
  tf2::Vector3 bfr = body_corner( 1, -1);
  tf2::Vector3 bbl = body_corner(-1,  1);
  tf2::Vector3 bbr = body_corner(-1, -1);

  
  
  
  
  auto flipper_tip = [&](tf2::Vector3 body_corner_pos, double angle, int lf_sign, bool right_side) {
    double roll = (lf_sign == 1) ? M_PI : 0.0;
    double pitch_ang = (lf_sign == -1) ? angle + M_PI : -angle;
    tf2::Quaternion fq;
    fq.setRPY(roll, pitch_ang, right_side ? M_PI : 0.0);
    tf2::Quaternion fq_world = quat * fq;
    tf2::Matrix3x3  fm(fq_world);
    return body_corner_pos + fm * tf2::Vector3(flipper_length_, 0, 0);
  };
  
  tf2::Vector3 ffl = flipper_tip(bfl, fl,  1, false);
  tf2::Vector3 ffr = flipper_tip(bfr, fr, -1, true);
  tf2::Vector3 fbl = flipper_tip(bbl, bl, -1, false);
  tf2::Vector3 fbr = flipper_tip(bbr, br,  1, true);

  
rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
auto sphere = [&](tf2::Vector3 p, int id) {
  Marker m;

  m.header.frame_id = "base_link_search_point";
  m.header.stamp    = stamp;

  m.ns = "simplify_kinematics";
  m.id = id;

  m.type   = Marker::SPHERE;
  m.action = Marker::ADD;

  m.pose.position.x = p.x();
  m.pose.position.y = p.y();
  m.pose.position.z = p.z();

  m.pose.orientation.x = 0.0;
  m.pose.orientation.y = 0.0;
  m.pose.orientation.z = 0.0;
  m.pose.orientation.w = 1.0;

  m.scale.x = 0.05;
  m.scale.y = 0.05;
  m.scale.z = 0.05;

  setMarkerColor(
      m,
      1.0f,
      0.0f,
      1.0f,
      0.8f);

  m.lifetime = dur(0.0);

  return m;
};
  int id = 0;
  ma.markers.push_back(sphere(pos_com, id++));
  for (auto& p : {bfl, bfr, bbl, bbr}) ma.markers.push_back(sphere(p, id++));
  for (auto& p : {ffl, ffr, fbl, fbr}) ma.markers.push_back(sphere(p, id++));

  
Marker lines;

lines.header.frame_id = "base_link_search_point";
lines.header.stamp    = stamp;

lines.ns = "simplify_kinematics_line";
lines.id = 9;

lines.type   = Marker::LINE_LIST;
lines.action = Marker::ADD;

lines.pose.orientation.w = 1.0;

setMarkerColor(
    lines,
    0.0f,
    0.0f,
    0.0f,
    0.8f);

lines.scale.x = 0.01;
lines.lifetime = dur(0.0);

drawLine(lines, bfl, bfr);
drawLine(lines, bfr, bbr);
drawLine(lines, bbr, bbl);
drawLine(lines, bbl, bfl);
drawLine(lines, bfl, bbr);
drawLine(lines, bfr, bbl);

drawLine(lines, bfl, ffl);
drawLine(lines, bfr, ffr);
drawLine(lines, bbl, fbl);
drawLine(lines, bbr, fbr);

ma.markers.push_back(lines);

  
  
  
  

  
  tf2::Quaternion wheel_q;
  wheel_q.setRPY(M_PI / 2, 0, 0);
  tf2::Quaternion wheel_orient = quat * wheel_q;

  std::array<tf2::Vector3, 4> wheels{
    pos_com + mat * tf2::Vector3( body_length_/2,  body_gap_/2, 0),
    pos_com + mat * tf2::Vector3( body_length_/2, -body_gap_/2, 0),
    pos_com + mat * tf2::Vector3(-body_length_/2,  body_gap_/2, 0),
    pos_com + mat * tf2::Vector3(-body_length_/2, -body_gap_/2, 0)
  };
  addWheelSet(ma, wheels[0], wheels[2], wheel_orient, quat, body_thickness_, 100);
  addWheelSet(ma, wheels[1], wheels[3], wheel_orient, quat, body_thickness_, 200);
  addWheelSet(ma, ffl, tf2::Vector3(body_length_/2,  body_width_/2, 0), wheel_orient, quat, flipper_width_, 300);
  addWheelSet(ma, ffr, tf2::Vector3(body_length_/2, -body_width_/2, 0), wheel_orient, quat, flipper_width_, 400);
  addWheelSet(ma, fbl, tf2::Vector3(-body_length_/2,  body_width_/2, 0), wheel_orient, quat, flipper_width_, 500);
  addWheelSet(ma, fbr, tf2::Vector3(-body_length_/2, -body_width_/2, 0), wheel_orient, quat, flipper_width_, 600);

  pub_->publish(ma);
}
