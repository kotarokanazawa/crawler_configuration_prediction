// global_costmap_builder.hpp
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>

#include <Eigen/Dense>

#include <string>
#include <vector>
#include <filesystem>
#include <memory>
#include <std_srvs/srv/set_bool.hpp>

// CSV/PNG
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>

// Terrain patch evaluator
#include <Costmap/terrain_patch_evaluator.hpp>
#include <Costmap/terrain_patch_types.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <mutex>

class GlobalCostmapBuilder : public rclcpp::Node
{
public:
    explicit GlobalCostmapBuilder(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    // =============================
    // ROS callbacks
    // =============================
    void cb(const grid_map_msgs::msg::GridMap::SharedPtr msg);
    void onTimer();

    // =============================
    // Core processing
    // =============================
    void buildAndPublish(const grid_map::GridMap &in);
    void buildAndPublish(const grid_map::GridMap &in,
                         bool restrict_to_base_window,
                         bool accumulate_output,
                         const std::vector<uint8_t>* recompute_mask = nullptr);
    grid_map::GridMap prepareInputForCostmap(const grid_map::GridMap& in) const;
    void applyElevationMedianFilter(grid_map::GridMap& map) const;
    std::vector<uint8_t> makeChangedCellMask(
        const grid_map::GridMap& current,
        const grid_map::GridMap* previous) const;

    // PatchResult -> layer value
    static double getValueByBaseName(const std::string& base, const PatchResult& r);

    // =============================
    // Layer / yaw utilities
    // =============================
    std::string layerName(const std::string &base_name, int yaw_index) const;
    double yawAtBin(int i) const;

    // =============================
    // CSV / image export
    // =============================
    void onSaveCsv(const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                   std::shared_ptr<std_srvs::srv::SetBool::Response> res);

    static std::string timeString(const rclcpp::Time &t);
    static std::string timeStringForDir(const rclcpp::Time &t);
    static void ensureDir(const std::filesystem::path &p);

    void saveCsvs(const grid_map::GridMap &in,
                  const grid_map::GridMap &out,
                  const rclcpp::Time &stamp) const;

    void writeOutLayerCsv(const grid_map::GridMap &out,
                          const std::string &layer,
                          const std::filesystem::path &dir,
                          const std::string &filename) const;

    void writeMapLayerCsv(const grid_map::GridMap &map,
                          const std::string &layer,
                          const std::filesystem::path &dir,
                          const std::string &filename) const;

    bool writeLayerPng(const grid_map::GridMap &map,
                       const std::string &layer,
                       const std::filesystem::path &dir,
                       const std::string &filename_png) const;

private:
    // =============================
    // ROS
    // =============================
    rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_;
    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr benchmark_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr save_csv_srv_;

    bool dbg_enable_ = false;
    bool dbg_once_   = true;
    double dbg_x_=0, dbg_y_=0, dbg_yaw_=0;
    std::string dbg_layer_;

    // =============================
    // Parameters
    // =============================
    std::string input_topic_;
    std::string output_topic_;

    std::string height_layer_;
    bool assume_unknown_as_odom_z0_{false};
    double unknown_assumed_height_{0.0};
    bool elevation_median_filter_enable_{false};
    int elevation_median_filter_window_{3};
    bool recompute_changed_cells_only_{false};
    double terrain_change_height_epsilon_{0.01};
    double terrain_change_recompute_padding_{0.0};

    double xy_step_;
    int yaw_bins_;
    double yaw_min_;
    double yaw_max_;
    double publish_rate_;

    std::vector<std::string> out_layer_bases_;

    // evaluator
    std::unique_ptr<TerrainPatchEvaluator> evaluator_;
    std::string polynomial_structure_;
    int reference_type_{0};
    int method_body_{0};
    int method_flipper_{0};
    bool use_flipper_aware_contact_ratio_{false};

    TerrainPatchEvaluator::RobotGeometry geom_;
    TerrainPatchEvaluator::PatchWindow window_;
    TerrainPatchEvaluator::ConvexParams convex_;

    // =============================
    // State
    // =============================
    bool has_map_{false};
    grid_map::GridMap last_in_;

    // =============================
    // CSV export
    // =============================
    std::string csv_base_path_;
    bool save_csv_requested_{false};

    struct DebugPose {
        double x{0}, y{0}, yaw{0};
        bool enable{false};
    };

    std::vector<DebugPose> dbg_poses_;
    std::unordered_map<std::string, bool> dbg_slot_active_;
    bool dbg_fired_once_{false};

    // search window (global ROI)
    bool   use_search_window_{false};
    double search_center_x_{0.0};
    double search_center_y_{0.0};
    double search_length_{5.0};
    double search_width_{5.0};
    bool use_geometrical_parameters_{true};

    bool extractSearchWindow(const grid_map::GridMap& in,
                              grid_map::GridMap& out) const;
    bool extractBaseFrameWindow(const grid_map::GridMap& in,
                                grid_map::GridMap& out) const;
    bool isInsideBaseFrameWindow(double x, double y) const;
    bool useBaseFrameWindowMode() const;
    void mergeAccumulatedCostmap(const grid_map::GridMap& update,
                                 grid_map::GridMap& merged);

    std::string costmap_update_mode_{"full"};
    std::string odom_topic_{"/odom"};
    double base_window_length_{2.4};
    double base_window_width_{2.4};
    mutable std::mutex odom_mtx_;
    bool have_odom_{false};
    nav_msgs::msg::Odometry odom_;

    // RViz 2D Nav Goal -> debug target
    bool nav_goal_enable_{true};
    std::string nav_goal_topic_{"/move_base_simple/goal"};

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr nav_goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
    std::string mode_topic_{"/incremental_navigation/mode"};
    bool global_mode_frozen_{false};

    std::mutex nav_goal_mtx_;
    bool nav_goal_valid_{false};
    Pose2D nav_goal_pose_{};

    std::string nav_goal_slot_id_active_;
    bool nav_goal_slot_active_{false};

    void onNavGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    // map
    mutable std::mutex map_mtx_;
    grid_map::GridMap last_roi_;
    grid_map::GridMap accumulated_costmap_;
    grid_map::GridMap last_costmap_input_;
    bool has_roi_ = false;
    bool has_accumulated_costmap_ = false;
    bool has_last_costmap_input_ = false;

    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr build_costmap_srv_;
    bool build_requested_ = false;
    bool auto_build_costmap_ = false;
    bool auto_build_completed_ = false;
    bool rebuild_on_map_update_ = false;
    bool freeze_on_goal_ = false;
    bool costmap_frozen_on_goal_ = false;

    void onBuildCostmap(const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                        std::shared_ptr<std_srvs::srv::SetBool::Response> res);

    void debugEvaluatePose(const Pose2D& pose, const std::string& dbg_prefix);
    void disableAllDebugPoses();
    void disableDebugPose(const Pose2D& pose);
};
