#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <tf2_ros/transform_broadcaster.h>

class TwistBased2DNavGoal : public rclcpp::Node
{
public:
  TwistBased2DNavGoal()
  : rclcpp::Node("twist_based_2d_nav_goal"),
    initialized_(false),
    rate_hz_(30.0)
  {
    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", 1,
      std::bind(&TwistBased2DNavGoal::goalCallback, this, std::placeholders::_1));

    twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 1,
      std::bind(&TwistBased2DNavGoal::twistCallback, this, std::placeholders::_1));

    
    
    initial_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 1,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        current_pose_.header = msg->header;
        current_pose_.pose = msg->pose.pose;
        latest_twist_ = geometry_msgs::msg::Twist();   
        initialized_ = true;
        last_update_time_ = this->now();
        RCLCPP_DEBUG(this->get_logger(), "Start pose received: (%.2f, %.2f)",
                     current_pose_.pose.position.x, current_pose_.pose.position.y);
      });

    dynamic_goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal_dynamic", 1);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz_),
      std::bind(&TwistBased2DNavGoal::timerCallback, this));

  }

private:
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr dynamic_goal_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::PoseStamped current_pose_;
  geometry_msgs::msg::Twist latest_twist_;
  bool initialized_;
  double rate_hz_;
  rclcpp::Time last_update_time_;

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    current_pose_ = *msg;
    initialized_ = true;
    last_update_time_ = this->now();
    RCLCPP_DEBUG(this->get_logger(), "Goal received: (%.2f, %.2f)",
                 current_pose_.pose.position.x, current_pose_.pose.position.y);
  }

  void twistCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    latest_twist_ = *msg;
  }

  void timerCallback()
  {
    if (!initialized_) return;

    auto now = this->now();
    double dt = (now - last_update_time_).seconds();
    last_update_time_ = now;
    
    
    if (dt <= 0.0) {
      dynamic_goal_pub_->publish(current_pose_);
      return;
    }

    double yaw = tf2::getYaw(current_pose_.pose.orientation);
    double dx  = latest_twist_.linear.x  * std::cos(yaw) * dt
               - latest_twist_.linear.y  * std::sin(yaw) * dt;
    double dy  = latest_twist_.linear.x  * std::sin(yaw) * dt
               + latest_twist_.linear.y  * std::cos(yaw) * dt;
    yaw += latest_twist_.angular.z * dt;

    current_pose_.pose.position.x += dx;
    current_pose_.pose.position.y += dy;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    current_pose_.pose.orientation = tf2::toMsg(q);
    current_pose_.header.stamp = now;

    dynamic_goal_pub_->publish(current_pose_);

    
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now;
    tf.header.frame_id = "map";
    tf.child_frame_id = "search_point";
    tf.transform.translation.x = current_pose_.pose.position.x;
    tf.transform.translation.y = current_pose_.pose.position.y;
    tf.transform.translation.z = current_pose_.pose.position.z;
    tf.transform.rotation = current_pose_.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TwistBased2DNavGoal>());
  rclcpp::shutdown();
  return 0;
}
