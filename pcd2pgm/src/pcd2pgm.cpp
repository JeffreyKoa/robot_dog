#include "pcd2pgm/pcd2pgm.hpp"

#include "nav2_map_server/map_io.hpp"

#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

#include <rclcpp/qos.hpp>

namespace pcd2pgm
{
PCLFiltersNode::PCLFiltersNode(const rclcpp::NodeOptions & options) : Node("pcd2pgm", options)
{
  declareParameters();
  getParameters();

  rclcpp::QoS map_qos(10);  // initialize to default
  map_qos.transient_local();
  map_qos.reliable();
  map_qos.keep_last(1);

  pcd_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  map_publisher_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic_name_, map_qos);

  RCLCPP_INFO(get_logger(), "thre_z_min: %f", thre_z_min_);
  RCLCPP_INFO(get_logger(), "file: %s", pcd_file_.c_str());
  RCLCPP_INFO(get_logger(), "pos: %lu, size: %lu", pcd_file_.rfind(".ply"), pcd_file_.size());

  int ret = 0;
  if (pcd_file_.rfind(".ply") == pcd_file_.size() - 4) {
    ret = pcl::io::loadPLYFile<pcl::PointXYZ>(pcd_file_, *pcd_cloud);
  } else if(pcd_file_.rfind(".pcd") == pcd_file_.size() - 4) {
    ret = pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_file_, *pcd_cloud);
  } else {
    RCLCPP_ERROR(get_logger(), "Couldn't support file type: %s, only pcd and ply.", pcd_file_.c_str());
    return;
  }

  if (ret == -1) {
    RCLCPP_ERROR(get_logger(), "Couldn't read file: %s", pcd_file_.c_str());
    return;
  }

  RCLCPP_INFO(get_logger(), "Initial point cloud size: %lu", pcd_cloud->points.size());
  
  showZRange();

  // remove NaN point
  std::vector<int> indices;
  pcl::removeNaNFromPointCloud(*pcd_cloud, *pcd_cloud, indices);
  RCLCPP_INFO(get_logger(), "After remove NaN points, point cloud size: %lu", pcd_cloud->points.size());

  passThroughFilter(thre_z_min_, thre_z_max_, flag_pass_through_);
  downSampleFilter(cloud_after_PassThrough_, leaf_size_);
  radiusOutlierFilter(cloud_downsampled_, thre_radius_, thres_point_count_);
  statisticalOutlierFilter(cloud_after_Radius_, mean_k_, td_mul_);
  setMapTopicMsg(cloud_after_statistical_, map_topic_msg_);

  RCLCPP_INFO(get_logger(), "flag_map_file: %d", flag_map_file_);
  if (flag_map_file_) {

    nav2_map_server::SaveParameters save_parameters;
    setMapParameters(save_parameters);
    nav2_map_server::saveMapToFile(map_topic_msg_, save_parameters);
    
    rclcpp::shutdown();
    return;
  } else {
    time_ = create_wall_timer(std::chrono::seconds(1), std::bind(&PCLFiltersNode::publishMap, this));
  }
  
}

PCLFiltersNode::~PCLFiltersNode() {}

void PCLFiltersNode::publishMap() { map_publisher_->publish(map_topic_msg_); }

void PCLFiltersNode::declareParameters()
{
  declare_parameter("file_path", "/home/robot/maps/cloud/map_0731.ply");
  declare_parameter("thre_z_min", 0.5);
  declare_parameter("thre_z_max", 2.0);
  declare_parameter("flag_pass_through", false);
  declare_parameter("thre_radius", 0.5);
  declare_parameter("map_resolution", 0.05);
  declare_parameter("thres_point_count", 10);
  declare_parameter("map_topic_name", "map");
  declare_parameter("flag_map_file", true);
  declare_parameter("map_file_name", "map01");
  declare_parameter("mean_k", 50);
  declare_parameter("td_mul", 1.0);
  declare_parameter("leaf_size", 0.05);
}

void PCLFiltersNode::getParameters()
{
  get_parameter("file_path", pcd_file_);
  get_parameter("thre_z_min", thre_z_min_);
  get_parameter("thre_z_max", thre_z_max_);
  get_parameter("flag_pass_through", flag_pass_through_);
  get_parameter("thre_radius", thre_radius_);
  get_parameter("map_resolution", map_resolution_);
  get_parameter("thres_point_count", thres_point_count_);
  get_parameter("map_topic_name", map_topic_name_);
  get_parameter("flag_map_file", flag_map_file_);
  get_parameter("map_file_name", map_file_name_);
  get_parameter("mean_k", mean_k_);
  get_parameter("td_mul", td_mul_);
  get_parameter("leaf_size", leaf_size_);
}

void PCLFiltersNode::setMapParameters(nav2_map_server::SaveParameters & save_parameters)
{
    std::string full_file_path = map_file_name_;
    int pos1 = map_file_name_.rfind("/");
    int pos2 = pcd_file_.rfind("/");
    if (pos1 == -1 && pos2 != -1) {
      full_file_path = pcd_file_.substr(0, pos2+1) + map_file_name_;
    }
    save_parameters.map_file_name = full_file_path;
    RCLCPP_INFO(get_logger(), "save to map file: %s", full_file_path.c_str());
}

void PCLFiltersNode::showZRange()
{
  double z_min = std::numeric_limits<double>::max();
  double z_max = std::numeric_limits<double>::lowest();

  if (pcd_cloud->points.empty()) {
    RCLCPP_WARN(get_logger(), "Point cloud is empty!");
    return;
  }

  for (const auto & point : pcd_cloud->points) {
    z_min = std::min(z_min, (double)point.z);
    z_max = std::max(z_max, (double)point.z);
  }

  RCLCPP_WARN(get_logger(), "pcd z range: %f, %f", z_min, z_max);
}

void PCLFiltersNode::passThroughFilter(
  const double & thre_low, const double & thre_high, const bool & flag_in)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr capt(new pcl::PointCloud<pcl::PointXYZ>);
  cloud_after_PassThrough_ = capt;

  pcl::PassThrough<pcl::PointXYZ> passthrough;
  passthrough.setInputCloud(pcd_cloud);
  passthrough.setFilterFieldName("z");
  passthrough.setFilterLimits(thre_low, thre_high);
  passthrough.setNegative(flag_in);
  passthrough.filter(*cloud_after_PassThrough_);

  RCLCPP_INFO(
    get_logger(), "After PassThrough filtering (%f, %f), point cloud size: %lu", thre_low, thre_high,
    cloud_after_PassThrough_->points.size());
}

void PCLFiltersNode::downSampleFilter(const pcl::PointCloud<pcl::PointXYZ>::Ptr & pcd_cloud0, const double & leaf_size)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  cloud_downsampled_ = cloud;

  if (leaf_size <= 0.0f) {
    cloud_downsampled_ = pcd_cloud0;
    return;
  }
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(pcd_cloud0);
  vg.setLeafSize(leaf_size, leaf_size, leaf_size); // 体素大小0.05m
  vg.filter(*cloud_downsampled_);

  RCLCPP_INFO(
    get_logger(), "After downSample (%f), point cloud size: %lu", leaf_size,
    cloud_downsampled_->points.size());

}

void PCLFiltersNode::radiusOutlierFilter(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & pcd_cloud0, const double & radius,
  const int & thre_count)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr car(new pcl::PointCloud<pcl::PointXYZ>);
  cloud_after_Radius_ = car;

  pcl::RadiusOutlierRemoval<pcl::PointXYZ> radiusoutlier;
  radiusoutlier.setInputCloud(pcd_cloud0);
  radiusoutlier.setRadiusSearch(radius);
  radiusoutlier.setMinNeighborsInRadius(thre_count);
  radiusoutlier.filter(*cloud_after_Radius_);

  RCLCPP_INFO(
    get_logger(), "After RadiusOutlier filtering (%f, %u), point cloud size: %lu", radius, thre_count,
    cloud_after_Radius_->points.size());
}

void PCLFiltersNode::statisticalOutlierFilter(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & pcd_cloud0, const int & mean_k,
  const double & td_mul)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZ>);
  cloud_after_statistical_ = tmp;

  pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
  sor.setInputCloud(pcd_cloud0); // 设置输入点云
  sor.setMeanK(mean_k); // 设置邻域点数
  sor.setStddevMulThresh(td_mul); // 设置标准差倍数阈值
  sor.filter(*cloud_after_statistical_); // 执行滤波并保存结果

  RCLCPP_INFO(
    get_logger(), "After StatisticalOutlier filtering (%u, %f), point cloud size: %lu", mean_k, td_mul,
    cloud_after_statistical_->points.size());
}

void PCLFiltersNode::setMapTopicMsg(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, nav_msgs::msg::OccupancyGrid & msg)
{
  msg.header.stamp = now();
  msg.header.frame_id = "map";

  msg.info.map_load_time = now();
  msg.info.resolution = map_resolution_;

  double x_min = std::numeric_limits<double>::max();
  double x_max = std::numeric_limits<double>::lowest();
  double y_min = std::numeric_limits<double>::max();
  double y_max = std::numeric_limits<double>::lowest();

  if (cloud->points.empty()) {
    RCLCPP_WARN(get_logger(), "Point cloud is empty!");
    return;
  }

  for (const auto & point : cloud->points) {
    x_min = std::min(x_min, (double)point.x);
    x_max = std::max(x_max, (double)point.x);
    y_min = std::min(y_min, (double)point.y);
    y_max = std::max(y_max, (double)point.y);
  }

  msg.info.origin.position.x = x_min;
  msg.info.origin.position.y = y_min;
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.x = 0.0;
  msg.info.origin.orientation.y = 0.0;
  msg.info.origin.orientation.z = 0.0;
  msg.info.origin.orientation.w = 1.0;

  msg.info.width = std::ceil((x_max - x_min) / map_resolution_);
  msg.info.height = std::ceil((y_max - y_min) / map_resolution_);
  msg.data.assign(msg.info.width * msg.info.height, 0);

  for (const auto & point : cloud->points) {
    int i = std::floor((point.x - x_min) / map_resolution_);
    int j = std::floor((point.y - y_min) / map_resolution_);

    if (i >= 0 && i < msg.info.width && j >= 0 && j < msg.info.height) {
      msg.data[i + j * msg.info.width] = 100;
    }
  }

  RCLCPP_INFO(get_logger(), "Map data size: %lu", msg.data.size());
}

}  // namespace pcd2pgm

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pcd2pgm::PCLFiltersNode)