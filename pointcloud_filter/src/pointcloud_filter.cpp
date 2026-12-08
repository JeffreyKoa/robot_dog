#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ddt_msgs/msg/dock_status.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/string.hpp"

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>  
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>
#include <pcl/filters/filter.h>  
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h> 
#include <pcl/filters/extract_indices.h>



struct PlaneBasis
{
  Eigen::Vector3d e_x;
  Eigen::Vector3d e_y;
  Eigen::Vector3d e_z;
};
struct PointXYZRTColor
{
  pcl::PointXYZ point;

  size_t ring;  // ring number if available

  float radius;  // cylindrical coords on XY Plane
  float theta;   // angle deg on XY plane

  size_t radial_div;  // index of the radial division to which this point belongs to

  size_t red;    // Red component  [0-255]
  size_t green;  // Green Component[0-255]
  size_t blue;   // Blue component [0-255]

  size_t original_index;  // index of this point in the source pointcloud
};
typedef std::vector<PointXYZRTColor> PointCloudXYZRTColor;

class PointCloudFilter : public rclcpp::Node
{
  using PointType = pcl::PointXYZI;
public:
  PointCloudFilter() : Node("pointcloud_filter")
  {
    // --- Define ROS Parameters ---
    // Topics
    this->declare_parameter<std::string>("pointcloud_topic", "/cloud_raw");
    this->declare_parameter<std::string>("filtered_pc_topic", "/cloud_filtered");
    this->declare_parameter<bool>("publish_filtered_pointcloud", true);

    declareParameters();
    getParameters();
    resolveGeometryMode();

    // --- Get Topic Names ---
    std::string pointcloud_topic, filtered_pc_topic;
    this->get_parameter("pointcloud_topic", pointcloud_topic);
    this->get_parameter("filtered_pc_topic", filtered_pc_topic);
    // --- Publishers ---
    filtered_pc_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(filtered_pc_topic, 10);
    last_stop_hit_time_ = this->now();
    last_slow_hit_time_ = last_stop_hit_time_;
    last_sweep_hit_time_ = last_stop_hit_time_;
    last_temp_cleanup_ = last_stop_hit_time_;
    if (fz_enable_) {
      forward_zone_pub_ = this->create_publisher<std_msgs::msg::UInt8>(fz_topic_, rclcpp::QoS(1));
      sweep_zone_pub_ = this->create_publisher<std_msgs::msg::UInt8>(fz_sweep_topic_, rclcpp::QoS(1));
      RCLCPP_INFO(
        this->get_logger(),
        "forward_zone enabled: topic=%s tiers=[FAR<=%.2f/MID<=%.2f/NEAR<=%.2f]+%.2f hyst "
        "stop=[%.2f..%.2fm,|y|<=%.2fm] z=[%.2f..%.2fm] min_pts=%d hold=(%.2fs/%.2fs) "
        "sweep_topic=%s ring=%.2fm min_pts=%d hold=%.2fs "
        "confidence_filter=%s(min=%u) zone_conf=%s(min=%u)",
        fz_topic_.c_str(), fz_tier_far_x_, fz_tier_mid_x_, fz_tier_near_x_, fz_tier_hysteresis_x_,
        fz_min_x_, fz_stop_max_x_, fz_stop_half_y_,
        fz_min_z_, fz_max_z_, fz_min_points_, fz_slow_hold_sec_, fz_stop_hold_sec_,
        fz_sweep_topic_.c_str(), fz_sweep_ring_radius_, fz_sweep_min_points_, fz_sweep_hold_sec_,
        conf_filter_enable_ ? "on" : "off", static_cast<unsigned>(conf_min_),
        zone_conf_enable_ ? "on" : "off", static_cast<unsigned>(zone_conf_min_));
    }
    // --- Subscribers ---
    // QoS 深度 1(keep_last):真机实测深度 10 在滤波耗时>输入周期时积压 4~6 帧,
    // 输出点云滞后达 1.2s(cloud_raw 仅 0.15s)。深度 1 只保留最新帧,
    // 丢旧帧的代价远小于滞后(见 docs/20261130/D1避障测试报告-20261130.md 待办3)。
    pointcloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      pointcloud_topic, rclcpp::QoS(1),
      std::bind(&PointCloudFilter::pointCloudCallback, this, std::placeholders::_1));

    // --- Get ROS Parameters ---
    // Get parameters
    this->get_parameter("publish_filtered_pointcloud", pub_filtered_pointcloud_);


    RCLCPP_INFO(this->get_logger(), 
      "PointCloud filter node has started with the following parameters:\n"
      "pointcloud_topic: %s (frame_stride=%d)\n"
      "zpass filter enabled: %s\n"
      "box filter enabled: %s, (%f, %f, %f, %f, %f, %f)\n"
      "statistical filter enabled: %s\n"
      "ransac filter enabled: %s\n"
      "ray filter enabled: %s\n"
      "radius filter enabled: %s\n"
      "temporal filter enabled: %s\n"
      "publish_filtered_pointcloud: %s\n",
      pointcloud_topic.c_str(), frame_stride_,
      zpass_enable_ ? "true" : "false", 
      box_enable_ ? "true" : "false", 
      box_min_x_, box_max_x_, box_min_y_, box_max_y_, box_min_z_, box_max_z_, 
      stat_enable_ ? "true" : "false", 
      ransac_enable_ ? "true" : "false", 
      ray_enable_ ? "true" : "false", 
      radius_enable_ ? "true" : "false", 
      temp_enable_ ? "true" : "false", 
      pub_filtered_pointcloud_ ? "true" : "false");
  }

private:
  void declareParameters()
  {
    // z pass filter
    this->declare_parameter<bool>("z_pass_filter.enable", true);
    this->declare_parameter<float>("z_pass_filter.low", -0.3);
    this->declare_parameter<float>("z_pass_filter.high", 1.0);

    // box filter
    this->declare_parameter<bool>("box_filter.enable", true);
    this->declare_parameter<float>("box_filter.min_x", 0.0);
    this->declare_parameter<float>("box_filter.max_x", 0.3);
    this->declare_parameter<float>("box_filter.min_y", -0.3);
    this->declare_parameter<float>("box_filter.max_y", 0.3);
    this->declare_parameter<float>("box_filter.min_z", -0.3);
    this->declare_parameter<float>("box_filter.max_z", 0.0);

    // statistical filter
    this->declare_parameter<bool>("statistical_filter.enable", true);
    this->declare_parameter<int>("statistical_filter.mean_k", 50);
    this->declare_parameter<double>("statistical_filter.std_mul", 1.0);

    // ransac filter
    this->declare_parameter<bool>("ransac_filter.enable", true);
    this->declare_parameter<int>("ransac_filter.max_iterations", 1000);
    this->declare_parameter<double>("ransac_filter.leaf_size", 0.03);
    this->declare_parameter<double>("ransac_filter.plane_slope_threshold", 10.0);
    this->declare_parameter<double>("ransac_filter.height_threshold", 0.03);
    this->declare_parameter<double>("ransac_filter.outlier_threshold", 0.03);

    // ray filter
    this->declare_parameter<bool>("ray_filter.enable", false);
    this->declare_parameter<double>("ray_filter.z_offset", 0.30);              
    this->declare_parameter<double>("ray_filter.radial_divider_angle", 1.0);   
    this->declare_parameter<double>("ray_filter.local_max_slope", 12.0);       
    this->declare_parameter<double>("ray_filter.initial_max_slope", 12.0);    
    this->declare_parameter<double>("ray_filter.general_max_slope", 12.0);     
    this->declare_parameter<double>("ray_filter.min_height_threshold", 0.08);  
    this->declare_parameter<double>("ray_filter.reclass_distance_threshold", 0.5); 
    this->declare_parameter<double>("ray_filter.concentric_divider_distance", 0.05); 
    this->declare_parameter<int>("ray_filter.initial_point_count", 3); 

    // radius filter
    this->declare_parameter<bool>("radius_filter.enable", true);
    this->declare_parameter<double>("radius_filter.radius", 0.5);
    this->declare_parameter<int>("radius_filter.min_pts", 30);

    // temporal filter (2026-12-07 路线A 时域去噪,对标 ONS2 两帧体素一致性):
    // 仅保留连续两帧均出现的点,删单帧闪烁/拖点;近场"曾出现即保留"兜底玻璃等
    // 帧间不稳定回波(见 temporalFilter 注释)。
    this->declare_parameter<bool>("temporal_filter.enable", true);
    this->declare_parameter<double>("temporal_filter.voxel_size", 0.05);
    this->declare_parameter<double>("temporal_filter.miss_time_sec", 1.0);
    this->declare_parameter<double>("temporal_filter.near_keep_radius", 1.2);

    // frame stride (抽帧)
    this->declare_parameter<int>("frame_stride", 2);

    // 物理拼接状态由统一 launch 参数传入；split/combined 不等同于 biped/quadruped 控制器模式。
    // 必须由导航 launch 显式指定物理 profile，禁止静默套用另一种机身尺寸。
    this->declare_parameter<std::string>("geometry.mode", "");
    this->declare_parameter<std::string>(
      "geometry.dock_status_topic", "system_status_broadcaster/dock");
    this->declare_parameter<double>("geometry.dock_status_warn_sec", 5.0);
    this->declare_parameter<double>("geometry.box_front_margin", 0.085);
    this->declare_parameter<double>("geometry.box_rear_margin", 0.037);
    this->declare_parameter<double>("geometry.sweep_margin", 0.20);
    this->declare_parameter<double>("geometry.split.lidar_to_base_x", 0.151);
    this->declare_parameter<double>("geometry.split.lidar_to_base_z", 0.145);
    this->declare_parameter<double>("geometry.split.length", 0.375);
    this->declare_parameter<double>("geometry.split.width", 0.493);
    this->declare_parameter<double>("geometry.combined.lidar_to_base_x", 0.3385);
    this->declare_parameter<double>("geometry.combined.lidar_to_base_z", 0.145);
    this->declare_parameter<double>("geometry.combined.length", 0.750);
    this->declare_parameter<double>("geometry.combined.width", 0.493);

    // forward zone detection (2026-12-04 方案A; 2026-12-04 分层安全重构)
    this->declare_parameter<bool>("forward_zone.enable", true);
    this->declare_parameter<std::string>("forward_zone.topic", "odin1/forward_zone_state");
    this->declare_parameter<double>("forward_zone.lidar_to_base_x", 0.3385);
    this->declare_parameter<double>("forward_zone.lidar_to_base_y", 0.0);
    this->declare_parameter<double>("forward_zone.lidar_to_base_z", 0.145);
    this->declare_parameter<double>("forward_zone.min_x", 0.52);
    this->declare_parameter<double>("forward_zone.slow_max_x", 1.95);
    this->declare_parameter<double>("forward_zone.slow_half_y", 0.30);
    this->declare_parameter<double>("forward_zone.stop_max_x", 0.78);
    this->declare_parameter<double>("forward_zone.stop_half_y", 0.45);
    this->declare_parameter<double>("forward_zone.min_z", 0.02);
    this->declare_parameter<double>("forward_zone.max_z", 1.00);
    this->declare_parameter<int>("forward_zone.min_points", 4);
    this->declare_parameter<double>("forward_zone.slow_hold_sec", 0.6);
    this->declare_parameter<double>("forward_zone.stop_hold_sec", 0.3);
    // 分档限速(进入阈值,退出 +tier_hysteresis_x 迟滞):FAR<=1.80->0.20, MID<=1.40->0.14, NEAR<=1.00->0.10
    this->declare_parameter<double>("forward_zone.tier_far_x", 1.80);
    this->declare_parameter<double>("forward_zone.tier_mid_x", 1.40);
    this->declare_parameter<double>("forward_zone.tier_near_x", 1.00);
    this->declare_parameter<double>("forward_zone.tier_hysteresis_x", 0.10);
    // 近身扫掠环:以 base 中心为圆心 ring_radius 内任意点 -> 禁前进+禁转向(防 U-turn 扫墙/扫箱)
    this->declare_parameter<std::string>("forward_zone.sweep_topic", "odin1/sweep_zone_state");
    this->declare_parameter<double>("forward_zone.sweep_ring_radius", 0.65);
    this->declare_parameter<int>("forward_zone.sweep_min_points", 3);
    this->declare_parameter<double>("forward_zone.sweep_hold_sec", 0.3);
    // Odin confidence 字段(§5.4.1: 0~1300,官方推荐滤波阈值 30~35,FAQ Q5.2):
    // 边缘噪点/近距拖点 confidence 低,用其过滤代价图输入并可选门控前向分区。
    this->declare_parameter<bool>("confidence_filter.enable", true);
    this->declare_parameter<int>("confidence_filter.min_confidence", 30);
    this->declare_parameter<bool>("forward_zone.zone_min_confidence_enable", false);
    this->declare_parameter<int>("forward_zone.zone_min_confidence", 10);
  }

  void getParameters()
  {
    // z pass filter
    this->get_parameter("z_pass_filter.enable", zpass_enable_);
    this->get_parameter("z_pass_filter.low", zpass_low_);
    this->get_parameter("z_pass_filter.high", zpass_high_);
    // box filter
    this->get_parameter("box_filter.enable", box_enable_);
    this->get_parameter("box_filter.min_x", box_min_x_);
    this->get_parameter("box_filter.max_x", box_max_x_);
    this->get_parameter("box_filter.min_y", box_min_y_);
    this->get_parameter("box_filter.max_y", box_max_y_);
    this->get_parameter("box_filter.min_z", box_min_z_);
    this->get_parameter("box_filter.max_z", box_max_z_);
    // statistical filter
    this->get_parameter("statistical_filter.enable", stat_enable_);
    this->get_parameter("statistical_filter.mean_k", stat_mean_k_);
    this->get_parameter("statistical_filter.std_mul", stat_std_mul_);
    // ransac filter
    this->get_parameter("ransac_filter.enable", ransac_enable_);
    this->get_parameter("ransac_filter.max_iterations", ransac_max_iterations_);
    this->get_parameter("ransac_filter.leaf_size", ransac_leaf_size_);
    this->get_parameter("ransac_filter.plane_slope_threshold", ransac_plane_slope_threshold_);
    this->get_parameter("ransac_filter.height_threshold", ransac_height_threshold_);
    this->get_parameter("ransac_filter.outlier_threshold", ransac_outlier_threshold_);
    // ray filter
    this->get_parameter("ray_filter.enable", ray_enable_);
    this->get_parameter("ray_filter.z_offset", ray_z_offset_);              
    this->get_parameter("ray_filter.radial_divider_angle", ray_radial_divider_angle_);   
    this->get_parameter("ray_filter.local_max_slope", ray_local_max_slope_);       
    this->get_parameter("ray_filter.initial_max_slope", ray_initial_max_slope_);    
    this->get_parameter("ray_filter.general_max_slope", ray_general_max_slope_);     
    this->get_parameter("ray_filter.min_height_threshold", ray_min_height_threshold_);  
    this->get_parameter("ray_filter.reclass_distance_threshold", ray_reclass_distance_threshold_); 
    this->get_parameter("ray_filter.concentric_divider_distance", ray_concentric_divider_distance_); 
    this->get_parameter("ray_filter.initial_point_count", ray_initial_point_count_);   

    //radius filter
    this->get_parameter("radius_filter.enable", radius_enable_);
    this->get_parameter("radius_filter.radius", radius_radius_);
    this->get_parameter("radius_filter.min_pts", radius_min_pts_);

    // temporal filter (2026-12-07 路线A)
    this->get_parameter("temporal_filter.enable", temp_enable_);
    this->get_parameter("temporal_filter.voxel_size", temp_voxel_size_);
    this->get_parameter("temporal_filter.miss_time_sec", temp_miss_time_sec_);
    this->get_parameter("temporal_filter.near_keep_radius", temp_near_keep_radius_);
    temp_voxel_size_ = std::max(0.02, temp_voxel_size_);
    temp_miss_time_sec_ = std::max(0.0, temp_miss_time_sec_);
    temp_near_keep_radius_ = std::max(0.0, temp_near_keep_radius_);

    // frame stride
    this->get_parameter("frame_stride", frame_stride_);
    if (frame_stride_ < 1) {
      frame_stride_ = 1;
    }

    // forward zone detection (2026-12-04 方案A)
    this->get_parameter("forward_zone.enable", fz_enable_);
    this->get_parameter("forward_zone.topic", fz_topic_);
    this->get_parameter("forward_zone.lidar_to_base_x", fz_lidar_to_base_x_);
    this->get_parameter("forward_zone.lidar_to_base_y", fz_lidar_to_base_y_);
    this->get_parameter("forward_zone.lidar_to_base_z", fz_lidar_to_base_z_);
    this->get_parameter("forward_zone.min_x", fz_min_x_);
    this->get_parameter("forward_zone.slow_max_x", fz_slow_max_x_);
    this->get_parameter("forward_zone.slow_half_y", fz_slow_half_y_);
    this->get_parameter("forward_zone.stop_max_x", fz_stop_max_x_);
    this->get_parameter("forward_zone.stop_half_y", fz_stop_half_y_);
    this->get_parameter("forward_zone.min_z", fz_min_z_);
    this->get_parameter("forward_zone.max_z", fz_max_z_);
    this->get_parameter("forward_zone.min_points", fz_min_points_);
    this->get_parameter("forward_zone.slow_hold_sec", fz_slow_hold_sec_);
    this->get_parameter("forward_zone.stop_hold_sec", fz_stop_hold_sec_);
    this->get_parameter("forward_zone.tier_far_x", fz_tier_far_x_);
    this->get_parameter("forward_zone.tier_mid_x", fz_tier_mid_x_);
    this->get_parameter("forward_zone.tier_near_x", fz_tier_near_x_);
    this->get_parameter("forward_zone.tier_hysteresis_x", fz_tier_hysteresis_x_);
    this->get_parameter("forward_zone.sweep_topic", fz_sweep_topic_);
    this->get_parameter("forward_zone.sweep_ring_radius", fz_sweep_ring_radius_);
    this->get_parameter("forward_zone.sweep_min_points", fz_sweep_min_points_);
    this->get_parameter("forward_zone.sweep_hold_sec", fz_sweep_hold_sec_);
    this->get_parameter("confidence_filter.enable", conf_filter_enable_);
    this->get_parameter("confidence_filter.min_confidence", conf_min_int_);
    this->get_parameter("forward_zone.zone_min_confidence_enable", zone_conf_enable_);
    this->get_parameter("forward_zone.zone_min_confidence", zone_conf_min_int_);
    conf_min_ = static_cast<uint16_t>(std::max(0, std::min(1300, conf_min_int_)));
    zone_conf_min_ = static_cast<uint16_t>(std::max(0, std::min(1300, zone_conf_min_int_)));
    fz_min_points_ = std::max(1, fz_min_points_);
    fz_slow_hold_sec_ = std::max(0.0, fz_slow_hold_sec_);
    fz_stop_hold_sec_ = std::max(0.0, fz_stop_hold_sec_);
    fz_tier_hysteresis_x_ = std::max(0.0, fz_tier_hysteresis_x_);
    fz_sweep_min_points_ = std::max(1, fz_sweep_min_points_);
    fz_sweep_hold_sec_ = std::max(0.0, fz_sweep_hold_sec_);
    fz_tier_exit_x_[0] = 0.0;
    fz_tier_exit_x_[1] = fz_tier_far_x_;
    fz_tier_exit_x_[2] = fz_tier_mid_x_;
    fz_tier_exit_x_[3] = fz_tier_near_x_;
  }

  // split/combined 是物理拼接 profile；DockStatus 只负责核对 launch 选择，
  // get_controller_status 返回控制器模式，不作为物理拼接状态来源。
  void resolveGeometryMode()
  {
    this->get_parameter("geometry.mode", geometry_mode_);
    this->get_parameter("geometry.dock_status_topic", geometry_dock_status_topic_);
    this->get_parameter("geometry.dock_status_warn_sec", geometry_dock_status_warn_sec_);
    this->get_parameter("geometry.box_front_margin", geometry_box_front_margin_);
    this->get_parameter("geometry.box_rear_margin", geometry_box_rear_margin_);
    this->get_parameter("geometry.sweep_margin", geometry_sweep_margin_);
    this->get_parameter("geometry.split.lidar_to_base_x", geometry_split_x_);
    this->get_parameter("geometry.split.lidar_to_base_z", geometry_split_z_);
    this->get_parameter("geometry.split.length", geometry_split_length_);
    this->get_parameter("geometry.split.width", geometry_split_width_);
    this->get_parameter("geometry.combined.lidar_to_base_x", geometry_combined_x_);
    this->get_parameter("geometry.combined.lidar_to_base_z", geometry_combined_z_);
    this->get_parameter("geometry.combined.length", geometry_combined_length_);
    this->get_parameter("geometry.combined.width", geometry_combined_width_);

    geometry_mode_pub_ = this->create_publisher<std_msgs::msg::String>(
      "odin1/geometry_mode", rclcpp::QoS(1).transient_local().reliable());

    // 兼容旧本地参数值；新配置使用物理拼接状态命名。
    if (geometry_mode_ == "biped") {
      geometry_mode_ = "split";
    } else if (geometry_mode_ == "quadruped") {
      geometry_mode_ = "combined";
    }
    if (geometry_mode_ != "split" && geometry_mode_ != "combined") {
      RCLCPP_FATAL(this->get_logger(),
        "geometry.mode='%s' 非法; 必须显式选择 split 或 combined，拒绝使用错误机身几何",
        geometry_mode_.c_str());
      throw std::invalid_argument(
        "pointcloud_filter geometry.mode must be explicitly set to split or combined");
    }
    applyGeometryMode(geometry_mode_ == "split");

    geometry_status_start_ = std::chrono::steady_clock::now();
    dock_status_subscription_ = this->create_subscription<ddt_msgs::msg::DockStatus>(
      geometry_dock_status_topic_, rclcpp::QoS(10),
      std::bind(&PointCloudFilter::dockStatusCallback, this, std::placeholders::_1));
    geometry_status_watchdog_ = this->create_wall_timer(
      std::chrono::seconds(1), std::bind(&PointCloudFilter::geometryStatusWatchdog, this));
  }

  void applyGeometryMode(bool split)
  {
    const double length = split ? geometry_split_length_ : geometry_combined_length_;
    const double width = split ? geometry_split_width_ : geometry_combined_width_;
    const double forward_zone_x_shift = (length - geometry_combined_length_) / 2.0;
    fz_lidar_to_base_x_ = split ? geometry_split_x_ : geometry_combined_x_;
    fz_lidar_to_base_z_ = split ? geometry_split_z_ : geometry_combined_z_;

    // 前向区间使用 base_link 中心坐标。按半车长差平移 x 阈值，
    // 让分体与合体从相同车头净空处开始限速和停车。
    fz_min_x_ += forward_zone_x_shift;
    fz_slow_max_x_ += forward_zone_x_shift;
    fz_stop_max_x_ += forward_zone_x_shift;
    fz_tier_far_x_ += forward_zone_x_shift;
    fz_tier_mid_x_ += forward_zone_x_shift;
    fz_tier_near_x_ += forward_zone_x_shift;
    fz_tier_exit_x_[0] = 0.0;
    fz_tier_exit_x_[1] = fz_tier_far_x_;
    fz_tier_exit_x_[2] = fz_tier_mid_x_;
    fz_tier_exit_x_[3] = fz_tier_near_x_;

    // box_filter works in the raw lidar frame. Convert official base-frame length
    // and the existing reflection margins through the selected sensor offset.
    box_min_x_ = static_cast<float>(-length / 2.0 - geometry_box_rear_margin_ - fz_lidar_to_base_x_);
    box_max_x_ = static_cast<float>( length / 2.0 + geometry_box_front_margin_ - fz_lidar_to_base_x_);
    fz_sweep_ring_radius_ = std::hypot(length / 2.0, width / 2.0) + geometry_sweep_margin_;

    std_msgs::msg::String msg;
    msg.data = split ? "split" : "combined";
    geometry_mode_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(),
      "assembly geometry -> %s: lidar_to_base=(%.4f,%.4f) footprint=%.3fx%.3f "
      "box_x=[%.3f,%.3f]m forward_zone_x_shift=%.3fm "
      "forward_zone=[min=%.3f slow_max=%.3f stop_max=%.3f]m sweep_ring=%.3fm",
      msg.data.c_str(), fz_lidar_to_base_x_, fz_lidar_to_base_z_, length, width,
      box_min_x_, box_max_x_, forward_zone_x_shift, fz_min_x_, fz_slow_max_x_,
      fz_stop_max_x_, fz_sweep_ring_radius_);
  }

  void dockStatusCallback(const ddt_msgs::msg::DockStatus::SharedPtr msg)
  {
    if (!msg) {
      return;
    }

    if (!dock_status_seen_ ||
        msg->present != dock_status_last_present_ ||
        msg->slave != dock_status_last_slave_ ||
        msg->connect != dock_status_last_connect_) {
      dock_status_seen_ = true;
      dock_status_last_present_ = msg->present;
      dock_status_last_slave_ = msg->slave;
      dock_status_last_connect_ = msg->connect;
      dock_status_stable_samples_ = 1;
      dock_status_signature_logged_ = false;
      return;
    }

    ++dock_status_stable_samples_;
    if (dock_status_stable_samples_ < 3 || dock_status_signature_logged_) {
      return;
    }

    // 已有现场只读记录证实 present=true/slave=false/connect=false 对应分离单机。
    // connect=true 的合体映射尚未在本机合体测试中核实，只作为候选状态提示。
    if (msg->present && !msg->slave && !msg->connect) {
      if (geometry_mode_ == "split") {
        RCLCPP_INFO(this->get_logger(),
          "DockStatus matches the observed split signature "
          "(present=%d slave=%d connect=%d)",
          static_cast<int>(msg->present), static_cast<int>(msg->slave),
          static_cast<int>(msg->connect));
      } else {
        RCLCPP_ERROR(this->get_logger(),
          "assembly_mode mismatch: launch selected %s but DockStatus matches the "
          "observed split signature (present=%d slave=%d connect=%d); stop navigation "
          "and select the matching profile",
          geometry_mode_.c_str(), static_cast<int>(msg->present),
          static_cast<int>(msg->slave), static_cast<int>(msg->connect));
      }
    } else if (msg->present && msg->connect) {
      if (geometry_mode_ == "combined") {
        RCLCPP_WARN(this->get_logger(),
          "DockStatus reports present=1/connect=1 (combined candidate), but this "
          "mapping has not been verified on a combined D1; manually confirm the "
          "physical latch before treating assembly_mode=combined as confirmed");
      } else {
        RCLCPP_ERROR(this->get_logger(),
          "assembly_mode mismatch candidate: launch selected split but DockStatus "
          "reports present=1/connect=1; combined mapping is not yet verified, "
          "so stop navigation and confirm the physical state/profile");
      }
    } else {
      RCLCPP_WARN(this->get_logger(),
        "DockStatus signature is not classified from verified evidence "
        "(present=%d slave=%d connect=%d); configured assembly_mode=%s remains in "
        "effect and physical state needs manual confirmation",
        static_cast<int>(msg->present), static_cast<int>(msg->slave),
        static_cast<int>(msg->connect), geometry_mode_.c_str());
    }
    dock_status_signature_logged_ = true;
  }

  void geometryStatusWatchdog()
  {
    if (dock_status_seen_ || geometry_status_warned_) {
      return;
    }
    const auto elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - geometry_status_start_).count();
    if (elapsed >= geometry_dock_status_warn_sec_) {
      RCLCPP_WARN(this->get_logger(),
        "no DockStatus received on %s; configured assembly_mode=%s remains in effect",
        geometry_dock_status_topic_.c_str(), geometry_mode_.c_str());
      geometry_status_warned_ = true;
    }
  }

  void evaluateAndPublishForwardZone(const sensor_msgs::msg::PointCloud2::SharedPtr & msg)
  {
    if (!fz_enable_ || !forward_zone_pub_ || !sweep_zone_pub_) {
      return;
    }

    static constexpr uint8_t ZONE_CLEAR = 0;
    static constexpr uint8_t ZONE_FAR = 1;       // 前向限速 0.20 m/s
    static constexpr uint8_t ZONE_MID = 2;       // 前向限速 0.14 m/s
    static constexpr uint8_t ZONE_NEAR = 3;      // 前向限速 0.10 m/s
    static constexpr uint8_t ZONE_STOP_FWD = 4;  // 禁前进(保留转向/后退)

    // 观测有效性(2026-12-05 复审 P1-1):空帧/坏字段不是"无障碍",不得发布 CLEAR;
    // 不发布 -> sdk 侧 1.5s 超时 fail-closed 接管。有效帧但窗内无点 -> 才允许 CLEAR。
    if (!msg || msg->width == 0 || msg->height == 0 || msg->data.empty()) {
      return;
    }
    bool has_x = false, has_y = false, has_z = false;
    for (const auto & field : msg->fields) {
      if (field.name == "x" && field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
        has_x = true;
      } else if (field.name == "y" && field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
        has_y = true;
      } else if (field.name == "z" && field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
        has_z = true;
      }
    }
    if (!has_x || !has_y || !has_z) {
      if (!invalid_frame_logged_) {
        invalid_frame_logged_ = true;
        RCLCPP_WARN(this->get_logger(),
          "pointcloud missing x/y/z FLOAT32 fields: forward_zone not published (fail-closed)");
      }
      return;
    }

    int slow_pts = 0;
    int stop_pts = 0;
    int sweep_pts = 0;
    double nearest_x = std::numeric_limits<double>::infinity();
    {
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
      size_t idx = 0;
      const bool use_zone_conf = zone_conf_enable_ && conf_vec_.size() > 0;
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++idx) {
        const float lx = *iter_x;
        const float ly = *iter_y;
        const float lz = *iter_z;
        if (!std::isfinite(lx) || !std::isfinite(ly) || !std::isfinite(lz)) {
          continue;
        }
        // Odin confidence 门控(可选):近距拖点/FOV 边缘噪点 confidence 低(FAQ Q5.2)
        if (use_zone_conf && idx < conf_vec_.size() && conf_vec_[idx] < zone_conf_min_) {
          continue;
        }
        const double bz = static_cast<double>(lz) + fz_lidar_to_base_z_;
        if (bz < fz_min_z_ || bz > fz_max_z_) {
          continue;
        }
        const double bx = static_cast<double>(lx) + fz_lidar_to_base_x_;
        const double by = static_cast<double>(ly) + fz_lidar_to_base_y_;
        // 近身扫掠环:环内任意方位有点即触发(转向扫墙/扫箱保护)。
        // 排除车身自反射盒(box_filter 几何):狗头 0.45~0.60m 自反射点会
        // 永久点亮扫掠环(历史注释: 曾造成误停点),自盒内不可辨障碍由 STOP 窗兜底。
        const bool in_self_box =
          lx >= box_min_x_ && lx <= box_max_x_ &&
          ly >= box_min_y_ && ly <= box_max_y_ &&
          lz >= box_min_z_ && lz <= box_max_z_;
        if (!in_self_box && std::hypot(bx, by) <= fz_sweep_ring_radius_) {
          ++sweep_pts;
        }
        if (bx < fz_min_x_ || bx > fz_slow_max_x_) {
          continue;
        }
        const double abs_by = std::abs(by);
        if (abs_by <= fz_slow_half_y_) {
          ++slow_pts;
          if (bx < nearest_x) {
            nearest_x = bx;
          }
        }
        if (bx <= fz_stop_max_x_ && abs_by <= fz_stop_half_y_) {
          ++stop_pts;
        }
      }
    }

    const rclcpp::Time now = this->now();
    const bool stop_raw = (stop_pts >= fz_min_points_);
    const bool slow_raw = (slow_pts >= fz_min_points_) || stop_raw;
    if (stop_raw) {
      last_stop_hit_time_ = now;
      has_stop_hit_ = true;
    }
    if (slow_raw) {
      last_slow_hit_time_ = now;
      has_slow_hit_ = true;
    }
    const bool sweep_raw = (sweep_pts >= fz_sweep_min_points_);
    if (sweep_raw) {
      last_sweep_hit_time_ = now;
      has_sweep_hit_ = true;
    }

    const bool stop_active =
      stop_raw || (has_stop_hit_ && (now - last_stop_hit_time_).seconds() < fz_stop_hold_sec_);
    const bool sweep_active =
      sweep_raw || (has_sweep_hit_ && (now - last_sweep_hit_time_).seconds() < fz_sweep_hold_sec_);

    // 分档:按前向通道内最近障碍距离定档,档位下降带迟滞防抖。
    // 2026-12-05 复审修复:分档须达到 min_points 才生效,避免单点噪声(FOV 边缘噪点)
    // 把空旷走廊误压到 NEAR 0.10 m/s。
    int tier = ZONE_CLEAR;
    if (std::isfinite(nearest_x) && slow_pts >= fz_min_points_) {
      if (nearest_x <= fz_tier_near_x_) {
        tier = ZONE_NEAR;
      } else if (nearest_x <= fz_tier_mid_x_) {
        tier = ZONE_MID;
      } else if (nearest_x <= fz_tier_far_x_) {
        tier = ZONE_FAR;
      }
    }
    const int last_tier = static_cast<int>(last_tier_state_);
    if (tier < last_tier && last_tier > ZONE_CLEAR) {
      // 档位下降(障碍变远/消失):需越过退出迟滞或 hold 时长才真正降档
      if (std::isfinite(nearest_x)) {
        const double exit_x = fz_tier_exit_x_[last_tier] + fz_tier_hysteresis_x_;
        if (nearest_x <= exit_x) {
          tier = last_tier;
        }
      } else {
        const bool in_hold =
          has_slow_hit_ && (now - last_slow_hit_time_).seconds() < fz_slow_hold_sec_;
        if (in_hold) {
          tier = last_tier;
        }
      }
    }
    last_tier_state_ = static_cast<uint8_t>(tier);

    const uint8_t state = stop_active ? ZONE_STOP_FWD : static_cast<uint8_t>(tier);

    if (state != last_fz_state_ || sweep_active != last_sweep_state_) {
      RCLCPP_INFO(
        this->get_logger(),
        "forward_zone state %u -> %u (slow_pts=%d stop_pts=%d nearest=%.2f) sweep=%d (sweep_pts=%d)",
        static_cast<unsigned>(last_fz_state_), static_cast<unsigned>(state),
        slow_pts, stop_pts, std::isfinite(nearest_x) ? nearest_x : -1.0,
        sweep_active ? 1 : 0, sweep_pts);
      last_fz_state_ = state;
      last_sweep_state_ = sweep_active;
    }

    std_msgs::msg::UInt8 zone_msg;
    zone_msg.data = state;
    forward_zone_pub_->publish(zone_msg);
    std_msgs::msg::UInt8 sweep_msg;
    sweep_msg.data = sweep_active ? 1 : 0;
    sweep_zone_pub_->publish(sweep_msg);
  }

  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // 帧率统计(2026-12-05):真实 cloud_raw 到达率是停机公式 t_r 的标定输入
    ++rate_frames_;
    {
      const rclcpp::Time now = this->now();
      if (rate_window_start_.nanoseconds() == 0) {
        rate_window_start_ = now;
      } else if ((now - rate_window_start_).seconds() >= 10.0) {
        const double hz = static_cast<double>(rate_frames_) /
                          (now - rate_window_start_).seconds();
        RCLCPP_INFO(this->get_logger(), "cloud_raw frame rate: %.1f Hz (n=%zu)",
                    hz, rate_frames_);
        rate_frames_ = 0;
        rate_window_start_ = now;
      }
    }

    // Odin confidence 字段:每帧提取一次,供前向分区门控(满帧率)与代价图滤波共用。
    conf_vec_.clear();
    if (conf_filter_enable_ || (fz_enable_ && zone_conf_enable_)) {
      extractConfidence(msg, conf_vec_);
    }

    // 前向减速/防撞分区以原始点云满帧率判定，不吃 frame_stride 抽帧延迟。
    evaluateAndPublishForwardZone(msg);

    // 抽帧:每 frame_stride 帧只处理 1 帧。
    // 2026-11-30 板卡 load 峰值 18.3 减负(见 docs/20261130/D1巡航监测与运行
    // 分析-20261130.md 优化项2),同时对冲恢复 collision_monitor 后的点云回调负载;
    // 输入 10Hz → 输出 5Hz,与 local_costmap update_frequency 5Hz 匹配。
    frame_count_++;
    if (frame_count_ % static_cast<size_t>(frame_stride_) != 0) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    convertToPointCloud(msg, input_cloud);

    // 2026-12-01 起栈首帧可能为空,radius 滤波对空输入调用 KdTree 报
    // "Cannot create a KDTree with an empty input cloud" 警告;空输入直接跳过。
    if (input_cloud->points.empty()) {
      return;
    }

    RCLCPP_DEBUG(get_logger(), "Before filter, point cloud size: %lu", input_cloud->points.size());

    // 单遍融合：在一次线性遍历内同时完成去 NaN + Z 直通 + 车身 Box 剔除 + confidence 阈值，
    // 消除原 3 次全量点云堆内存分配与反复拷贝，并与 -O3 叠加压低单核占用。
    if (!msg->is_dense || zpass_enable_ || box_enable_ ||
        (conf_filter_enable_ && !conf_vec_.empty())) {
      filterNaNPassAndBox(input_cloud, !msg->is_dense);
      input_cloud = cloud_out_;
    }

    // 经 Z 直通或车身 Box 剔除后整帧可能变空；必须在 radius/stat/ransac/ray
    // 调用前再次判空，否则 KdTreeFLANN 对空点云报 Cannot create a KDTree 刷屏。
    if (!input_cloud->points.empty()) {
      if (stat_enable_) {
        statisticalOutlierFilter(input_cloud, stat_mean_k_, stat_std_mul_);
        input_cloud = cloud_out_;
      }

      if (!input_cloud->points.empty() && ransac_enable_) {
        RANSACGroundFilter(input_cloud);
        input_cloud = cloud_out_;
      }

      if (!input_cloud->points.empty() && ray_enable_) {
        RayGroundFilter(input_cloud);
        input_cloud = cloud_out_;
      }

      if (!input_cloud->points.empty() && temp_enable_) {
        // 与点云 header 同时间源,避免 this->now()(ROS) 与 stamp(SYSTEM) 混减崩溃。
        rclcpp::Time cloud_time(msg->header.stamp);
        if (cloud_time.nanoseconds() == 0) {
          cloud_time = this->now();
        }
        temporalFilter(input_cloud, cloud_time);
        input_cloud = cloud_out_;
      }

      if (!input_cloud->points.empty() && radius_enable_) {
        radiusOutlierFilter(input_cloud, radius_radius_, radius_min_pts_);
        input_cloud = cloud_out_;
      }
    }
    cloud_out_ = input_cloud;

    RCLCPP_DEBUG(get_logger(), "After filter, point cloud size: %lu", cloud_out_->points.size());
    // --- Step 4: Publish the Filtered 3D Point Cloud ---
    if(pub_filtered_pointcloud_)
    {
      publishFilteredPointCloud(msg->header, input_cloud);
    }

  }

  // Odin §5.4.1: cloud_raw 携带 confidence(0~1300)字段(官方推荐滤波阈值 30~35)。
  // 按消息点序提取,供 confidence 阈值滤波与前向分区门控复用;字段缺失时安全降级。
  void extractConfidence(const sensor_msgs::msg::PointCloud2::SharedPtr & msg,
                         std::vector<uint16_t> & out)
  {
    out.clear();
    uint8_t dtype = 0;
    bool found = false;
    for (const auto & field : msg->fields) {
      if (field.name == "confidence") {
        dtype = field.datatype;
        found = true;
        break;
      }
    }
    if (!found) {
      if (!conf_field_logged_) {
        conf_field_logged_ = true;
        RCLCPP_WARN(this->get_logger(),
          "pointcloud has no 'confidence' field; confidence filters disabled");
      }
      return;
    }
    out.reserve(msg->width * msg->height);
    if (dtype == sensor_msgs::msg::PointField::UINT16) {
      for (sensor_msgs::PointCloud2ConstIterator<uint16_t> it(*msg, "confidence");
           it != it.end(); ++it) {
        out.push_back(*it);
      }
    } else if (dtype == sensor_msgs::msg::PointField::UINT8) {
      for (sensor_msgs::PointCloud2ConstIterator<uint8_t> it(*msg, "confidence");
           it != it.end(); ++it) {
        out.push_back(*it);
      }
    } else if (dtype == sensor_msgs::msg::PointField::FLOAT32) {
      for (sensor_msgs::PointCloud2ConstIterator<float> it(*msg, "confidence");
           it != it.end(); ++it) {
        out.push_back(static_cast<uint16_t>(std::max(0.0f, *it)));
      }
    }
  }

  void convertToPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg, pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud)
  {
    // --- Step 0: Detect if the incoming pointcloud has intensity data ---
    bool has_intensity = false;
    bool is_float_type = false;
    for (const auto & field : msg->fields)
    {
      if (field.name == "intensity")
      {
        has_intensity = true;
        is_float_type = (field.datatype == sensor_msgs::msg::PointField::FLOAT32 ||
                    field.datatype == sensor_msgs::msg::PointField::FLOAT64);
        break;
      }
    }

    // --- Step 1: Convert the incoming message to a unified point cloud type ---    
    if (has_intensity && is_float_type)
    {
      // Convert directly if intensity exists
      pcl::fromROSMsg(*msg, *input_cloud);
    }
    else
    {
      // Convert to pcl::PointXYZ first
      pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::fromROSMsg(*msg, *temp_cloud);
      pcl::copyPointCloud(*temp_cloud, *input_cloud);   // xyz 拷贝，intensity 默认 0

      if (has_intensity && !is_float_type) {
        // 关键：根据你的雷达数据类型，这里使用 uint8_t
        sensor_msgs::PointCloud2ConstIterator<uint8_t> iter_intensity(*msg, "intensity");

        // 手动遍历并填充
        for (size_t i = 0; i < input_cloud->size(); ++i, ++iter_intensity)
        {
          pcl::PointXYZI& p = input_cloud->points[i];
          // 将 uint8 的强度值显式转换为 float
          p.intensity = static_cast<float>(*iter_intensity);
        }
      }
    }
  }

  void filterNaNPassAndBox(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
    bool check_finite)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>());
    filtered->points.reserve(input_cloud->points.size());
    // confidence 向量按消息点序对齐;仅在长度一致时启用(防御性)
    const bool use_conf = conf_filter_enable_ && (conf_vec_.size() == input_cloud->points.size());
    for (size_t i = 0; i < input_cloud->points.size(); ++i) {
      const auto & pt = input_cloud->points[i];
      if (check_finite && !(std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z))) {
        continue;
      }
      if (zpass_enable_ && (pt.z < zpass_low_ || pt.z > zpass_high_)) {
        continue;
      }
      if (box_enable_ &&
          pt.z >= box_min_z_ && pt.z <= box_max_z_ &&
          pt.x >= box_min_x_ && pt.x <= box_max_x_ &&
          pt.y >= box_min_y_ && pt.y <= box_max_y_)
      {
        continue;
      }
      if (use_conf && conf_vec_[i] < conf_min_) {
        continue;  // Odin confidence 阈值(FAQ 推荐 30~35):滤边缘噪点/近距拖点
      }
      filtered->points.push_back(pt);
    }
    filtered->header = input_cloud->header;
    filtered->width = static_cast<uint32_t>(filtered->points.size());
    filtered->height = 1;
    filtered->is_dense = true;
    cloud_out_ = filtered;
  }

  // 两帧时域一致性过滤(2026-12-07 路线A,对标 ONS2 odin_cloud_temporal_filter 思路,自研 O(N)):
  // - 上一帧体素化存 prev_voxels_;本帧点若同体素存在上一帧点则保留,单帧闪烁/拖点被删;
  // - 玻璃特例兜底:帧间不稳定的玻璃回波会两帧失配,近场(near_keep_radius 内)采用
  //   "曾出现即保留 miss_time_sec"的衰减记忆,避免一致性删除放大玻璃失明
  //   (2026-12-07 实测玻璃斜射回波稀疏、法向回波洪峰,均不可靠);
  // - 匹配在雷达系进行:机器人平移(<=0.28m/s @10Hz ~2.8cm/帧)在体素容差内,
  //   快速转向时远处点可能瞬时失配被删——代价图只沿存活点清障,旧标记保留,方向保守;
  //   前向分区/扫掠环走满帧率原始点云,不受本滤波影响。
  static uint64_t temporalVoxelKey(int64_t gx, int64_t gy, int64_t gz)
  {
    constexpr uint64_t mask = (1ull << 21) - 1;
    return ((static_cast<uint64_t>(gx) & mask) << 42) |
           ((static_cast<uint64_t>(gy) & mask) << 21) |
           (static_cast<uint64_t>(gz) & mask);
  }

  void temporalFilter(const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                      const rclcpp::Time & cloud_time)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>());
    out->points.reserve(input_cloud->points.size());
    out->header = input_cloud->header;
    const rclcpp::Time & now = cloud_time;

    std::vector<uint64_t> cur_voxels;
    cur_voxels.reserve(input_cloud->points.size());

    for (const auto & p : input_cloud->points) {
      const int64_t gx = static_cast<int64_t>(std::floor(p.x / temp_voxel_size_));
      const int64_t gy = static_cast<int64_t>(std::floor(p.y / temp_voxel_size_));
      const int64_t gz = static_cast<int64_t>(std::floor(p.z / temp_voxel_size_));
      const uint64_t key = temporalVoxelKey(gx, gy, gz);
      cur_voxels.push_back(key);

      bool keep = prev_voxels_.count(key) > 0;
      if (!keep) {
        const auto it = recent_voxels_.find(key);
        if (it != recent_voxels_.end() &&
            (now - it->second).seconds() <= temp_miss_time_sec_ &&
            std::hypot(p.x, p.y) <= temp_near_keep_radius_)
        {
          keep = true;  // 近场玻璃/闪烁障碍衰减记忆兜底
        }
      }
      if (keep) {
        out->points.push_back(p);
        recent_voxels_[key] = now;
      }
    }
    out->width = static_cast<uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;

    prev_voxels_.clear();
    prev_voxels_.insert(cur_voxels.begin(), cur_voxels.end());

    if ((now - last_temp_cleanup_).seconds() > 5.0) {
      last_temp_cleanup_ = now;
      for (auto it = recent_voxels_.begin(); it != recent_voxels_.end();) {
        if ((now - it->second).seconds() > temp_miss_time_sec_) {
          it = recent_voxels_.erase(it);
        } else {
          ++it;
        }
      }
    }
    cloud_out_ = out;
  }

  void radiusOutlierFilter(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud, const double & radius,
    const int & thre_count)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr car(new pcl::PointCloud<pcl::PointXYZI>);
    cloud_out_ = car;

    pcl::RadiusOutlierRemoval<pcl::PointXYZI> radiusoutlier;
    radiusoutlier.setInputCloud(input_cloud);
    radiusoutlier.setRadiusSearch(radius);
    radiusoutlier.setMinNeighborsInRadius(thre_count);
    radiusoutlier.filter(*cloud_out_);

    // RCLCPP_INFO(
    //   get_logger(), "After RadiusOutlier filtering (%f, %u), point cloud size: %lu", radius, thre_count,
    //   cloud_out_->points.size());
  }

  void statisticalOutlierFilter(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud, const int & mean_k,
    const double & td_mul)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZI>);
    cloud_out_ = tmp;

    pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
    sor.setInputCloud(input_cloud); // 设置输入点云
    sor.setMeanK(mean_k); // 设置邻域点数
    sor.setStddevMulThresh(td_mul); // 设置标准差倍数阈值
    sor.filter(*cloud_out_); // 执行滤波并保存结果

    // RCLCPP_INFO(
    //   get_logger(), "After StatisticalOutlier filtering (%u, %f), point cloud size: %lu", mean_k, td_mul,
    //   cloud_out_->points.size());
  }

  // RANSACGroundFilter start
  void RANSACGroundFilter(const pcl::PointCloud<PointType>::Ptr & input_cloud)
  {
    // RCLCPP_INFO(
    //   get_logger(), "Before RANSACGroundFilter filtering, point cloud size: %lu", 
    //   input_cloud->points.size());
    pcl::PointCloud<pcl::PointXYZI>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZI>);
    cloud_out_ = tmp;

    // downsample pointcloud to reduce ransac calculation cost
    pcl::PointCloud<PointType>::Ptr downsampled_cloud(new pcl::PointCloud<PointType>);
    downsampled_cloud->points.reserve(input_cloud->points.size());
    pcl::VoxelGrid<PointType> filter;
    filter.setInputCloud(input_cloud);
    filter.setLeafSize(ransac_leaf_size_, ransac_leaf_size_, ransac_leaf_size_);
    filter.filter(*downsampled_cloud);

    // apply ransac
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    applyRANSAC(downsampled_cloud, inliers, coefficients);

    if (coefficients->values.empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), std::chrono::milliseconds(1000).count(),
        "failed to find a plane");
      cloud_out_ = input_cloud;
      return;
    }

    // filter too tilt plane to avoid mis-fitting (e.g. fitting to wall plane)
    Eigen::Vector3d plane_normal(
      coefficients->values[0], coefficients->values[1], coefficients->values[2]);
    {
      // std::acos 值域 [0,180]，RANSAC 平面法线方向不定（同一水平面可返回朝上或朝下法线），
      // 必须取与竖直的锐角：2026-11-21 现场踩坑——法线朝下时 slope=168.85° 被误判为超阈值，
      // 实际是 11.15° 的正常地面；误判后原始点云直通 costmap，地板被打成致命格导致全图不可规划。
      const auto plane_slope_raw = std::abs(
        std::acos(plane_normal.dot(unit_vec_) / (plane_normal.norm() * unit_vec_.norm())) * 180 /
        M_PI);
      const auto plane_slope = std::min(plane_slope_raw, 180.0 - plane_slope_raw);
      if (plane_slope > ransac_plane_slope_threshold_) {
        cloud_out_ = input_cloud;
        RCLCPP_WARN(
          get_logger(), "ignore RANSACGroundFilter as plane_slope > threshold (%f, %f)",
          plane_slope, ransac_plane_slope_threshold_);
        return;
      }
    }

    // extract pointcloud from indices
    // pcl::PointCloud<PointType>::Ptr segment_ground_cloud_ptr(new pcl::PointCloud<PointType>);
    // pcl::PointCloud<PointType>::Ptr segment_no_ground_cloud_ptr(new pcl::PointCloud<PointType>);
    // extractPointsIndices(downsampled_cloud, *inliers, segment_ground_cloud_ptr, segment_no_ground_cloud_ptr);
    // const Eigen::Affine3d plane_affine = getPlaneAffine(*segment_ground_cloud_ptr, plane_normal);
    // pcl::PointCloud<PointType>::Ptr no_ground_cloud_ptr(new pcl::PointCloud<PointType>);


    // --- 用 RANSAC 平面系数在原始点云上重新确定地面点，用于计算质心 ---
    // 先保留降采样地面点，作为原始地面点过少时的 fallback
    pcl::PointCloud<PointType>::Ptr segment_ground_cloud_ptr(new pcl::PointCloud<PointType>);
    pcl::PointCloud<PointType>::Ptr segment_no_ground_cloud_ptr(new pcl::PointCloud<PointType>);
    extractPointsIndices(
      downsampled_cloud, *inliers, segment_ground_cloud_ptr, segment_no_ground_cloud_ptr);

    // 平面方程: A*x + B*y + C*z + D = 0
    const double a = coefficients->values[0];
    const double b = coefficients->values[1];
    const double c = coefficients->values[2];
    const double d = coefficients->values[3];
    const double norm = std::sqrt(a * a + b * b + c * c);

    pcl::PointCloud<PointType>::Ptr raw_ground_cloud(new pcl::PointCloud<PointType>);
    raw_ground_cloud->points.reserve(input_cloud->points.size());

    // 原始点云上可适当放宽距离阈值，吸收近处噪声和地面边缘点
    const double raw_ground_dist_thresh = ransac_outlier_threshold_ * 1.5;
    for (const auto & p : input_cloud->points) {
      const double dist = std::abs(a * p.x + b * p.y + c * p.z + d) / norm;
      if (dist < raw_ground_dist_thresh) {
        raw_ground_cloud->points.push_back(p);
      }
    }

    // 原始地面点足够多时用它算质心；否则回退到降采样地面点
    pcl::PointCloud<PointType>::Ptr centroid_ground_cloud;
    if (raw_ground_cloud->points.size() > 10) {
      centroid_ground_cloud = raw_ground_cloud;
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "Too few raw ground points (%lu), fallback to downsampled ground points",
        raw_ground_cloud->points.size());
      centroid_ground_cloud = segment_ground_cloud_ptr;
    }

    const Eigen::Affine3d plane_affine = getPlaneAffine(*centroid_ground_cloud, plane_normal);
    pcl::PointCloud<PointType>::Ptr no_ground_cloud_ptr(new pcl::PointCloud<PointType>);


    // use not downsampled pointcloud for extract pointcloud that higher than height threshold
    // for (const auto & p : input_cloud->points) {
    //   const Eigen::Vector3d transformed_point =
    //     plane_affine.inverse() * Eigen::Vector3d(p.x, p.y, p.z);
    //   if (std::abs(transformed_point.z()) > height_threshold_) {
    //     no_ground_cloud_ptr->points.push_back(p);
    //   }
    // }


    // 在遍历 input_cloud 进行高度过滤时
    for (const auto & p : input_cloud->points) {
        const Eigen::Vector3d transformed_point = plane_affine.inverse() * Eigen::Vector3d(p.x, p.y, p.z);
        
        // 计算到雷达的水平距离，动态调整高度阈值
        const double range = std::sqrt(p.x * p.x + p.y * p.y);
        // 例如：近处基础阈值0.01m，远处每增加10米，阈值增加0.01m
        const double adaptive_height_thresh = ransac_height_threshold_ + 0.001 * range; // 可按需调整系数        
        if (std::abs(transformed_point.z()) > adaptive_height_thresh) {
            no_ground_cloud_ptr->points.push_back(p);
        }
    }

    cloud_out_ = no_ground_cloud_ptr;
    // RCLCPP_INFO(
    //   get_logger(), "After RANSACGroundFilter filtering, point cloud size: %lu", 
    //   cloud_out_->points.size());
  }


  void applyRANSAC(
    const pcl::PointCloud<PointType>::Ptr & input, pcl::PointIndices::Ptr & output_inliers,
    pcl::ModelCoefficients::Ptr & output_coefficients)
  {
    pcl::SACSegmentation<PointType> seg;
    seg.setOptimizeCoefficients(true);
    seg.setRadiusLimits(0.3, std::numeric_limits<double>::max());
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(ransac_outlier_threshold_);
    seg.setInputCloud(input);
    seg.setMaxIterations(ransac_max_iterations_);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);  //seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setAxis(Eigen::Vector3f(0.0f, 0.0f, 1.0f));  // 参考轴：Z 轴
    seg.setEpsAngle(0.2f);  // 允许的角度偏差（弧度~11.5°），>0 才激活约束
    seg.setOptimizeCoefficients(true);
    seg.setNumberOfThreads(0); // 0 表示自动使用所有可用核心
    seg.segment(*output_inliers, *output_coefficients);
  }

  // 共用
  void extractPointsIndices(
    const pcl::PointCloud<PointType>::Ptr in_cloud_ptr, const pcl::PointIndices & in_indices,
    pcl::PointCloud<PointType>::Ptr out_only_indices_cloud_ptr,
    pcl::PointCloud<PointType>::Ptr out_removed_indices_cloud_ptr)
  {
    pcl::ExtractIndices<PointType> extract_ground;
    extract_ground.setInputCloud(in_cloud_ptr);
    extract_ground.setIndices(pcl::make_shared<pcl::PointIndices>(in_indices));

    extract_ground.setNegative(false);  // true removes the indices, false leaves only the indices
    extract_ground.filter(*out_only_indices_cloud_ptr);

    extract_ground.setNegative(true);  // true removes the indices, false leaves only the indices
    extract_ground.filter(*out_removed_indices_cloud_ptr);
  }

  Eigen::Affine3d getPlaneAffine(
    const pcl::PointCloud<PointType> segment_ground_cloud, const Eigen::Vector3d & plane_normal)
  {
    pcl::CentroidPoint<pcl::PointXYZI> centroid;
    for (const auto p : segment_ground_cloud.points) {
      centroid.add(p);
    }
    pcl::PointXYZ centroid_point;
    centroid.get(centroid_point);
    Eigen::Translation<double, 3> trans(centroid_point.x, centroid_point.y, centroid_point.z);
    const PlaneBasis basis = getPlaneBasis(plane_normal);
    Eigen::Matrix3d rot;
    rot << basis.e_x.x(), basis.e_y.x(), basis.e_z.x(), basis.e_x.y(), basis.e_y.y(), basis.e_z.y(),
      basis.e_x.z(), basis.e_y.z(), basis.e_z.z();
    return trans * rot;
  }

  PlaneBasis getPlaneBasis(const Eigen::Vector3d & plane_normal)
  {
    PlaneBasis basis;
    basis.e_z = plane_normal;
    basis.e_x = getArbitraryOrthogonalVector(plane_normal);
    basis.e_y = basis.e_x.cross(basis.e_z);
    return basis;
  }

  Eigen::Vector3d getArbitraryOrthogonalVector(const Eigen::Vector3d & input)
  {
    const double x = input.x();
    const double y = input.y();
    const double z = input.z();
    const double x2 = std::pow(x, 2);
    const double y2 = std::pow(y, 2);
    const double z2 = std::pow(z, 2);

    Eigen::Vector3d unit_vec{0, 0, 0};
    if (x2 <= y2 && x2 <= z2) {
      unit_vec.x() = 0;
      unit_vec.y() = z;
      unit_vec.z() = -y;
      unit_vec = unit_vec / std::sqrt(y2 + z2);
    } else if (y2 <= x2 && y2 <= z2) {
      unit_vec.x() = -z;
      unit_vec.y() = 0;
      unit_vec.z() = x;
      unit_vec = unit_vec / std::sqrt(z2 + x2);
    } else if (z2 <= x2 && z2 <= y2) {
      unit_vec.x() = y;
      unit_vec.y() = -x;
      unit_vec.z() = 0;
      unit_vec = unit_vec / std::sqrt(x2 + y2);
    }
    return unit_vec;
  }
  // RANSACGroundFilter end


  // RayGroundFilter start
  void RayGroundFilter(const pcl::PointCloud<PointType>::Ptr & input_cloud)
  {
    // RCLCPP_INFO(
    //   get_logger(), "in_RayGroundFilter filtering, point cloud size: %lu", 
    //   input_cloud->points.size());

    PointCloudXYZRTColor organized_points;
    std::vector<pcl::PointIndices> radial_division_indices;
    std::vector<PointCloudXYZRTColor> radial_ordered_clouds;

    radial_dividers_num_ = ceil(360 / ray_radial_divider_angle_);
    ConvertXYZIToRTZColor(
      input_cloud, organized_points, radial_division_indices, radial_ordered_clouds);

    pcl::PointIndices ground_indices, no_ground_indices;
    ClassifyPointCloud(radial_ordered_clouds, ground_indices, no_ground_indices);

    pcl::PointCloud<PointType>::Ptr ground_cloud_ptr(new pcl::PointCloud<PointType>);
    pcl::PointCloud<PointType>::Ptr no_ground_cloud_ptr(new pcl::PointCloud<PointType>);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr radials_cloud_ptr(new pcl::PointCloud<pcl::PointXYZRGB>);

    extractPointsIndices(input_cloud, ground_indices, ground_cloud_ptr, no_ground_cloud_ptr);

    cloud_out_ = no_ground_cloud_ptr;
    // RCLCPP_INFO(
    //   get_logger(), "out_RayGroundFilter filtering, point cloud size: %lu", 
    //   cloud_out_->points.size());
  }

  void ConvertXYZIToRTZColor(
    const pcl::PointCloud<PointType>::Ptr in_cloud, PointCloudXYZRTColor & out_organized_points,
    std::vector<pcl::PointIndices> & out_radial_divided_indices,
    std::vector<PointCloudXYZRTColor> & out_radial_ordered_clouds)
  {
    out_organized_points.resize(in_cloud->points.size());
    out_radial_divided_indices.clear();
    out_radial_divided_indices.resize(radial_dividers_num_);
    out_radial_ordered_clouds.resize(radial_dividers_num_);

    for (size_t i = 0; i < in_cloud->points.size(); i++) {
      PointXYZRTColor new_point;
      auto radius = static_cast<float>(sqrt(
        in_cloud->points[i].x * in_cloud->points[i].x +
        in_cloud->points[i].y * in_cloud->points[i].y));
      auto theta =
        static_cast<float>(atan2(in_cloud->points[i].y, in_cloud->points[i].x)) * 180 / M_PI;
      if (theta < 0) {
        theta += 360;
      }
      if (theta >= 360) {
        theta -= 360;
      }
      auto radial_div = static_cast<size_t>(floor(theta / ray_radial_divider_angle_));

      new_point.point.x = in_cloud->points[i].x;
      new_point.point.y = in_cloud->points[i].y;
      // 关键：仅算法判断用的 z 加上 z_offset，使地面在算法内部约为 0
      new_point.point.z = in_cloud->points[i].z + static_cast<float>(ray_z_offset_);
      // new_point.ring = in_cloud->points[i].ring;
      new_point.radius = radius;
      new_point.theta = theta;
      new_point.radial_div = radial_div;
      auto tmp = static_cast<size_t>(floor((new_point.radial_div % color_num_)/color_num_*255));
      new_point.red = tmp;
      new_point.green = tmp;
      new_point.blue = tmp;
      new_point.original_index = i;

      out_organized_points[i] = new_point;

      // radial divisions
      out_radial_divided_indices[radial_div].indices.push_back(i);

      out_radial_ordered_clouds[radial_div].push_back(new_point);
    }  // end for

    // order radial points on each division
    for (size_t i = 0; i < radial_dividers_num_; i++) {
      std::sort(
        out_radial_ordered_clouds[i].begin(), out_radial_ordered_clouds[i].end(),
        [](const PointXYZRTColor & a, const PointXYZRTColor & b) { return a.radius < b.radius; });
    }
  }

  // void ClassifyPointCloud(
  //   std::vector<PointCloudXYZRTColor> & in_radial_ordered_clouds,
  //   pcl::PointIndices & out_ground_indices, pcl::PointIndices & out_no_ground_indices)
  // {
  //   out_ground_indices.indices.clear();
  //   out_no_ground_indices.indices.clear();
  //   for (size_t i = 0; i < in_radial_ordered_clouds.size();
  //       i++)  // sweep through each radial division
  //   {
  //     float prev_radius = 0.f;
  //     float prev_height = 0.f;
  //     bool prev_ground = false;
  //     bool current_ground = false;
  //     for (size_t j = 0; j < in_radial_ordered_clouds[i].size();
  //         j++)  // loop through each point in the radial div
  //     {
  //       double local_max_slope = ray_local_max_slope_;
  //       if (j == 0) {
  //         local_max_slope = ray_initial_max_slope_;
  //       }

  //       float points_distance = in_radial_ordered_clouds[i][j].radius - prev_radius;
  //       float height_threshold = tan(DEG2RAD(local_max_slope)) * points_distance;
  //       float current_height = in_radial_ordered_clouds[i][j].point.z;
  //       float general_height_threshold =
  //         tan(DEG2RAD(ray_general_max_slope_)) * in_radial_ordered_clouds[i][j].radius;

  //       // for points which are very close causing the height threshold to be tiny,
  //       // set a minimum value
  //       if (height_threshold < ray_min_height_threshold_) {
  //         height_threshold = ray_min_height_threshold_;
  //       }
  //       // only check points which radius is larger than the concentric_divider
  //       if (points_distance < ray_concentric_divider_distance_) {
  //         current_ground = prev_ground;
  //       } else {
  //         // check current point height against the LOCAL threshold (previous point)
  //         if (
  //           current_height <= (prev_height + height_threshold) &&
  //           current_height >= (prev_height - height_threshold)) {
  //           // Check again using general geometry (radius from origin)
  //           // if previous points wasn't ground
  //           if (!prev_ground) {
  //             if (
  //               current_height <= general_height_threshold &&
  //               current_height >= -general_height_threshold) {
  //               current_ground = true;
  //             } else {
  //               current_ground = false;
  //             }
  //           } else {
  //             current_ground = true;
  //           }
  //         } else {
  //           // check if previous point is too far from previous one, if so classify again
  //           if (
  //             points_distance > ray_reclass_distance_threshold_ &&
  //             (current_height <= general_height_threshold &&
  //             current_height >= -general_height_threshold)) {
  //             current_ground = true;
  //           } else {
  //             current_ground = false;
  //           }
  //         }
  //       }  // end larger than concentric_divider

  //       if (current_ground) {
  //         out_ground_indices.indices.push_back(in_radial_ordered_clouds[i][j].original_index);
  //         prev_ground = true;
  //       } else {
  //         out_no_ground_indices.indices.push_back(in_radial_ordered_clouds[i][j].original_index);
  //         prev_ground = false;
  //       }

  //       prev_radius = in_radial_ordered_clouds[i][j].radius;
  //       prev_height = in_radial_ordered_clouds[i][j].point.z;
  //     }
  //   }
  // }

void ClassifyPointCloud(
    std::vector<PointCloudXYZRTColor> & in_radial_ordered_clouds,
    pcl::PointIndices & out_ground_indices, pcl::PointIndices & out_no_ground_indices)
{
    out_ground_indices.indices.clear();
    out_no_ground_indices.indices.clear();

    for (size_t i = 0; i < in_radial_ordered_clouds.size(); i++) {
        float prev_radius = 0.0f;
        float prev_height = 0.0f;
        bool prev_ground = false;
        bool current_ground = false;

        for (size_t j = 0; j < in_radial_ordered_clouds[i].size(); j++) {
            double local_max_slope = ray_local_max_slope_;
            const float current_radius = in_radial_ordered_clouds[i][j].radius;
            const float current_height = in_radial_ordered_clouds[i][j].point.z;
            const float general_height_threshold =
                std::tan(DEG2RAD(ray_general_max_slope_)) * current_radius;

            // --- 近处前几个点：使用更宽的初始坡度，并用全局锥体重新给机会 ---
            if (j < ray_initial_point_count_) {
                local_max_slope = ray_initial_max_slope_;
                if (current_height <= general_height_threshold &&
                    current_height >= -general_height_threshold) {
                    current_ground = true;
                    prev_ground = true;
                    out_ground_indices.indices.push_back(
                        in_radial_ordered_clouds[i][j].original_index);
                } else {
                    current_ground = false;
                    prev_ground = false;
                    out_no_ground_indices.indices.push_back(
                        in_radial_ordered_clouds[i][j].original_index);
                }
                prev_radius = current_radius;
                prev_height = current_height;
                continue;
            }

            const float points_distance = current_radius - prev_radius;
            float height_threshold =
                std::tan(DEG2RAD(local_max_slope)) * points_distance;

            // 近处用更小的固定兜底，避免 0.10m 把真实地面撑出局部锥体
            const double adaptive_min_height =
                (current_radius < 3.0) ? 0.05 : ray_min_height_threshold_;
            if (height_threshold < adaptive_min_height) {
                height_threshold = adaptive_min_height;
            }

            if (points_distance < ray_concentric_divider_distance_) {
                current_ground = prev_ground;
            } else {
                if (current_height <= (prev_height + height_threshold) &&
                    current_height >= (prev_height - height_threshold)) {
                    if (!prev_ground) {
                        current_ground =
                            (current_height <= general_height_threshold &&
                             current_height >= -general_height_threshold);
                    } else {
                        current_ground = true;
                    }
                } else {
                    if (points_distance > ray_reclass_distance_threshold_ &&
                        current_height <= general_height_threshold &&
                        current_height >= -general_height_threshold) {
                        current_ground = true;
                    } else {
                        current_ground = false;
                    }
                }
            }

            if (current_ground) {
                out_ground_indices.indices.push_back(
                    in_radial_ordered_clouds[i][j].original_index);
                prev_ground = true;
            } else {
                out_no_ground_indices.indices.push_back(
                    in_radial_ordered_clouds[i][j].original_index);
                prev_ground = false;
            }

            prev_radius = current_radius;
            prev_height = current_height;
        }
    }
  }
  // RayGroundFilter end

  void publishFilteredPointCloud(const std_msgs::msg::Header &header, pcl::PointCloud<pcl::PointXYZI>::Ptr cloud)
  {
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*cloud, cloud_msg);
    cloud_msg.header = header;
    filtered_pc_pub_->publish(cloud_msg);
  }


  // ROS2 interfaces
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_pc_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr forward_zone_pub_;

  // Filtering parameters
  bool pub_filtered_pointcloud_;

  // z pass filter param
  bool zpass_enable_;
  float zpass_low_; 
  float zpass_high_; 

  // box removal filter param
  bool box_enable_;
  float box_min_x_;
  float box_max_x_ ;
  float box_min_y_;
  float box_max_y_;
  float box_min_z_;
  float box_max_z_;

  // statistical filter param
  bool stat_enable_;
  int stat_mean_k_;
  float stat_std_mul_ ;

  // radius filter param
  bool radius_enable_;
  double radius_radius_;
  int radius_min_pts_ ;

  // temporal filter param (2026-12-07 路线A 时域去噪)
  bool temp_enable_ = true;
  double temp_voxel_size_ = 0.05;
  double temp_miss_time_sec_ = 1.0;
  double temp_near_keep_radius_ = 1.2;
  std::unordered_set<uint64_t> prev_voxels_;
  std::unordered_map<uint64_t, rclcpp::Time> recent_voxels_;
  rclcpp::Time last_temp_cleanup_;

  // frame stride param (抽帧)
  int frame_stride_;
  size_t frame_count_ = 0;

  // forward zone detection params & state
  bool fz_enable_ = true;
  std::string fz_topic_ = "odin1/forward_zone_state";
  double fz_lidar_to_base_x_ = 0.3385;
  double fz_lidar_to_base_y_ = 0.0;
  double fz_lidar_to_base_z_ = 0.145;
  double fz_min_x_ = 0.52;
  double fz_slow_max_x_ = 1.95;
  double fz_slow_half_y_ = 0.30;
  double fz_stop_max_x_ = 0.78;
  double fz_stop_half_y_ = 0.27;
  double fz_min_z_ = 0.02;
  double fz_max_z_ = 1.00;
  int fz_min_points_ = 4;
  double fz_slow_hold_sec_ = 0.6;
  double fz_stop_hold_sec_ = 0.3;
  // 分档限速阈值与迟滞(0.20/0.14/0.10 m/s)
  double fz_tier_far_x_ = 1.80;
  double fz_tier_mid_x_ = 1.40;
  double fz_tier_near_x_ = 1.00;
  double fz_tier_hysteresis_x_ = 0.10;
  double fz_tier_exit_x_[4] = {0.0, 1.80, 1.40, 1.00};
  // 近身扫掠环
  std::string fz_sweep_topic_ = "odin1/sweep_zone_state";
  double fz_sweep_ring_radius_ = 0.65;
  int fz_sweep_min_points_ = 3;
  double fz_sweep_hold_sec_ = 0.3;
  // Odin confidence 字段利用(§5.4.1, FAQ Q5.2 推荐阈值 30~35)
  bool conf_filter_enable_ = true;
  int conf_min_int_ = 30;
  uint16_t conf_min_ = 30;
  bool zone_conf_enable_ = false;
  int zone_conf_min_int_ = 10;
  uint16_t zone_conf_min_ = 10;
  std::vector<uint16_t> conf_vec_;
  bool conf_field_logged_ = false;
  bool invalid_frame_logged_ = false;
  // 站立物理拼接 profile；DockStatus 不用于推断匍匐/站立姿态。
  std::string geometry_mode_ = "combined";
  std::string geometry_dock_status_topic_ = "system_status_broadcaster/dock";
  double geometry_dock_status_warn_sec_ = 5.0;
  double geometry_box_front_margin_ = 0.085;
  double geometry_box_rear_margin_ = 0.037;
  double geometry_sweep_margin_ = 0.20;
  double geometry_split_x_ = 0.151;
  double geometry_split_z_ = 0.145;
  double geometry_split_length_ = 0.375;
  double geometry_split_width_ = 0.493;
  double geometry_combined_x_ = 0.3385;
  double geometry_combined_z_ = 0.145;
  double geometry_combined_length_ = 0.750;
  double geometry_combined_width_ = 0.493;
  bool dock_status_seen_ = false;
  bool dock_status_last_present_ = false;
  bool dock_status_last_slave_ = false;
  bool dock_status_last_connect_ = false;
  bool dock_status_signature_logged_ = false;
  bool geometry_status_warned_ = false;
  unsigned int dock_status_stable_samples_ = 0;
  std::chrono::steady_clock::time_point geometry_status_start_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr geometry_mode_pub_;
  rclcpp::Subscription<ddt_msgs::msg::DockStatus>::SharedPtr dock_status_subscription_;
  rclcpp::TimerBase::SharedPtr geometry_status_watchdog_;
  // 帧率统计(供 t_r 标定:真实 cloud_raw 到达率)
  size_t rate_frames_ = 0;
  rclcpp::Time rate_window_start_;
  bool has_stop_hit_ = false;
  bool has_slow_hit_ = false;
  bool has_sweep_hit_ = false;
  rclcpp::Time last_stop_hit_time_;
  rclcpp::Time last_slow_hit_time_;
  rclcpp::Time last_sweep_hit_time_;
  uint8_t last_fz_state_ = 255;
  uint8_t last_tier_state_ = 0;
  bool last_sweep_state_ = false;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr sweep_zone_pub_;

  //RANSACGroundFilter parameters
  bool ransac_enable_;
  double ransac_leaf_size_;
  double ransac_plane_slope_threshold_;
  double ransac_height_threshold_;  //0.1
  Eigen::Vector3d unit_vec_ = Eigen::Vector3d::UnitZ();
  double ransac_outlier_threshold_; //0.1
  int ransac_max_iterations_;

  // RayGroundFilter parameters
  bool ray_enable_;
  double ray_z_offset_ = 0.30;                    // lidar 到地面距离，正数表示地面在 lidar 下方
  double ray_radial_divider_angle_ = 1.0;         // 每个扇区角度
  double ray_local_max_slope_ = 12.0;             // 放宽：远处稀疏点之间允许更大坡度
  double ray_initial_max_slope_ = 12.0;            // 放宽：近处第一个点容忍噪声
  double ray_general_max_slope_ = 12.0;           // 放宽：全局锥体约束
  double ray_min_height_threshold_ = 0.08;        // 降低：近处点间距小，固定高度阈值不宜过大
  double ray_reclass_distance_threshold_ = 0.5;   // 增大：远处点间距大，避免频繁重分类
  double ray_concentric_divider_distance_ = 0.05; // 避免过近点跳变
  size_t ray_initial_point_count_;

  size_t radial_dividers_num_;
  const size_t color_num_ = 10;               // different number of color to generate

  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_out_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PointCloudFilter>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
