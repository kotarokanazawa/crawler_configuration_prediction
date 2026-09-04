#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <limits>
#include <fstream>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

class PointCloudToGridMap : public rclcpp::Node
{
public:
    explicit PointCloudToGridMap(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("pointcloud_to_gridmap", options)
    {
        double resolution      = this->declare_parameter<double>("resolution", 0.05);
        std::string frame_id   = this->declare_parameter<std::string>("frame_id", "map");
        double max_x           = this->declare_parameter<double>("max_x", 10.0);
        double max_y           = this->declare_parameter<double>("max_y", 10.0);
        std::string pointcloud_topic = this->declare_parameter<std::string>("pointcloud_topic", "/octomap_pointcloud");
        csv_save_path_         = this->declare_parameter<std::string>("csv_save_path", "/tmp/gridmap.csv");
        pcd_path_              = this->declare_parameter<std::string>("pcd_path", "");
        pcd_frame_id_          = this->declare_parameter<std::string>("pcd_frame_id", frame_id);
        publish_loaded_pointcloud_ = this->declare_parameter<bool>("publish_loaded_pointcloud", true);
        reset_on_update_         = this->declare_parameter<bool>("reset_on_update", true);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        gridmap_publisher_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
            "/grid_map", rclcpp::QoS(1).transient_local());
        pointcloud_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/loaded_pointcloud", rclcpp::QoS(1).transient_local());

        grid_map_.setFrameId(frame_id);
        grid_map_.setGeometry(grid_map::Length(max_x, max_y), resolution);
        grid_map_.add("elevation");
        resetGridMap();

        save_service_ = this->create_service<std_srvs::srv::Trigger>(
            "~/save_gridmap_csv",
            std::bind(&PointCloudToGridMap::saveGridMapCallback, this,
                      std::placeholders::_1, std::placeholders::_2));

        pointcloud_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            pointcloud_topic, 1,
            std::bind(&PointCloudToGridMap::pointCloudCallback, this, std::placeholders::_1));

        if (!pcd_path_.empty()) {
            loadPcdAndPublishGridMap();
        }

    }

private:
    void resetGridMap()
    {
        grid_map_["elevation"].setConstant(std::numeric_limits<float>::quiet_NaN());
    }

    void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        sensor_msgs::msg::PointCloud2 cloud = *msg;
        if (!msg->header.frame_id.empty() && msg->header.frame_id != grid_map_.getFrameId()) {
            try {
                const auto transform = tf_buffer_->lookupTransform(
                    grid_map_.getFrameId(), msg->header.frame_id, msg->header.stamp,
                    rclcpp::Duration::from_seconds(0.1));
                tf2::doTransform(*msg, cloud, transform);
            } catch (const tf2::TransformException& error) {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 2000,
                    "Waiting for point-cloud transform %s -> %s: %s",
                    msg->header.frame_id.c_str(), grid_map_.getFrameId().c_str(), error.what());
                return;
            }
        }
        cloud.header.frame_id = grid_map_.getFrameId();
        if (publish_loaded_pointcloud_) {
            pointcloud_publisher_->publish(cloud);
        }
        processPointCloud(cloud);
    }

    void processPointCloud(const sensor_msgs::msg::PointCloud2& msg)
    {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        pcl::fromROSMsg(msg, cloud);

        if (reset_on_update_) {
            resetGridMap();
        }

        for (const auto& point : cloud.points)
        {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
                continue;
            }

            grid_map::Index index;
            if (!grid_map_.getIndex(grid_map::Position(point.x, point.y), index)) {
                continue;
            }

            float& cell = grid_map_.at("elevation", index);
            if (!std::isfinite(cell) || point.z > cell) {
                cell = point.z;
            }
        }

        publishGridMap(msg.header.stamp);
    }

    void publishGridMap(const rclcpp::Time& stamp)
    {
        auto grid_map_msg = grid_map::GridMapRosConverter::toMessage(grid_map_);
        
        bool zero_stamp = (stamp.nanoseconds() == 0);
        grid_map_msg->header.stamp = zero_stamp ? this->now() : stamp;
        grid_map_msg->header.frame_id = grid_map_.getFrameId();

        gridmap_publisher_->publish(*grid_map_msg);
    }

    void loadPcdAndPublishGridMap()
    {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_path_, cloud) != 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load PCD file: %s", pcd_path_.c_str());
            return;
        }

        sensor_msgs::msg::PointCloud2 pointcloud_msg;
        pcl::toROSMsg(cloud, pointcloud_msg);
        pointcloud_msg.header.stamp = this->now();
        pointcloud_msg.header.frame_id = pcd_frame_id_;

        pointCloudCallback(std::make_shared<sensor_msgs::msg::PointCloud2>(pointcloud_msg));
        RCLCPP_INFO(this->get_logger(), "Loaded PCD file and published grid map: %s", pcd_path_.c_str());
    }

    void saveGridMapCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
        (void)req;
        std::ofstream file(csv_save_path_);
        if (!file.is_open()) {
            res->success = false;
            res->message = "Failed to open file: " + csv_save_path_;
            return;
        }

        file << "x,y,elevation\n";
        for (grid_map::GridMapIterator it(grid_map_); !it.isPastEnd(); ++it)
        {
            grid_map::Index index(*it);
            if (grid_map_.isValid(index, "elevation")) {
                grid_map::Position pos;
                grid_map_.getPosition(index, pos);
                double value = grid_map_.at("elevation", index);
                file << pos.x() << "," << pos.y() << "," << value << "\n";
            }
        }

        file.close();
        res->success = true;
        res->message = "Saved gridmap CSV to " + csv_save_path_;
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscriber_;
    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr gridmap_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_publisher_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
    grid_map::GridMap grid_map_;
    std::string csv_save_path_;
    std::string pcd_path_;
    std::string pcd_frame_id_;
    bool publish_loaded_pointcloud_;
    bool reset_on_update_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PointCloudToGridMap>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
