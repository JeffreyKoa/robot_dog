#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

double wallTimeSec() {
  using namespace std::chrono;
  return duration_cast<duration<double>>(system_clock::now().time_since_epoch()).count();
}

void removeQuietly(const std::string & path) {
  std::error_code ec;
  std::filesystem::remove(path, ec);
}

}  // namespace

/**
 * @brief 常驻缓存 map->base_link 位姿供控制台/巡检毫秒级读取（C++ 版）。
 *
 * 相比原 Python pose_cache：
 * 1. 用 C++ tf2_ros::TransformListener 替代 Python 反序列化 73Hz 全量 /tf（43~82% -> <2%）；
 * 2. 同步将最新 PoseStamped 发布至 /d1_nav/localized_pose，让 patrol_navigate 免订阅 /tf。
 */
class PoseCache : public rclcpp::Node {
public:
  PoseCache() : Node("pose_cache") {
    out_path_ = this->declare_parameter<std::string>("out_path", "/tmp/d1_pose.txt");
    stale_path_ = this->declare_parameter<std::string>("stale_path", "/tmp/d1_pose_stale.txt");
    traj_path_ = this->declare_parameter<std::string>("traj_path", "/tmp/d1_traj.csv");
    stale_sec_ = this->declare_parameter<double>("stale_sec", 3.0);
    const std::string pose_topic =
      this->declare_parameter<std::string>("pose_topic", "/d1_nav/localized_pose");
    const double rate_hz = std::max(0.2, this->declare_parameter<double>("rate_hz", 2.0));

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      pose_topic, rclcpp::QoS(5));

    // 启动即清空轨迹 CSV 并写表头，供事后画图分析行走路径（tf_t 为 TF 源时间戳，用于排查采样抖动与重定位跳变）
    {
      std::ofstream traj(traj_path_, std::ios::trunc);
      if (traj.is_open()) {
        traj << "t,x,y,yaw,tf_t\n";
      }
    }

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&PoseCache::tick, this));
  }

  void initTf() {
    buf_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buf_, shared_from_this(), false);
  }

  void cleanup() {
    removeQuietly(stale_path_);
  }

private:
  void tick() {
    if (!buf_) {
      return;
    }
    const double now_wall = wallTimeSec();
    std::string tf_err;
    if (!buf_->canTransform("map", "base_link", tf2::TimePointZero, &tf_err)) {
      if (last_ok_wall_ > 0.0 && (now_wall - last_ok_wall_) > stale_sec_) {
        std::ofstream sf(stale_path_, std::ios::trunc);
        if (sf.is_open()) {
          sf << "stale " << static_cast<long>(std::llround(now_wall - last_ok_wall_)) << "s\n";
        }
        last_ok_wall_ = 0.0;
      }
      return;
    }

    geometry_msgs::msg::TransformStamped t;
    try {
      t = buf_->lookupTransform("map", "base_link", tf2::TimePointZero);
    } catch (const std::exception &) {
      return;
    }

    const auto & tr = t.transform.translation;
    const auto & rq = t.transform.rotation;
    tf2::Quaternion q(rq.x, rq.y, rq.z, rq.w);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    // 原子覆盖写 /tmp/d1_pose.txt，格式与 tf2_echo 完全一致，防止并发读到半截文件
    const std::string tmp_out = out_path_ + ".tmp";
    {
      std::ofstream pf(tmp_out, std::ios::trunc);
      if (pf.is_open()) {
        pf << std::fixed << std::setprecision(3)
           << "- Translation: [" << tr.x << ", " << tr.y << ", " << tr.z << "]\n"
           << "- Rotation: in RPY (degree) ["
           << (roll * kRadToDeg) << ", "
           << (pitch * kRadToDeg) << ", "
           << (yaw * kRadToDeg) << "]\n";
      }
    }
    std::error_code ec;
    std::filesystem::rename(tmp_out, out_path_, ec);

    const double tf_stamp_sec =
      static_cast<double>(t.header.stamp.sec) +
      static_cast<double>(t.header.stamp.nanosec) * 1e-9;
    {
      std::ofstream traj(traj_path_, std::ios::app);
      if (traj.is_open()) {
        traj << std::fixed
             << std::setprecision(3) << now_wall << ","
             << std::setprecision(4) << tr.x << "," << tr.y << "," << yaw << ","
             << std::setprecision(3) << tf_stamp_sec << "\n";
      }
    }

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = t.header.stamp;
    pose_msg.header.frame_id = "map";
    pose_msg.pose.position.x = tr.x;
    pose_msg.pose.position.y = tr.y;
    pose_msg.pose.position.z = tr.z;
    pose_msg.pose.orientation = rq;
    pose_pub_->publish(pose_msg);

    if (std::filesystem::exists(stale_path_, ec)) {
      removeQuietly(stale_path_);
    }
    last_ok_wall_ = now_wall;
  }

  std::string out_path_;
  std::string stale_path_;
  std::string traj_path_;
  double stale_sec_ = 3.0;
  double last_ok_wall_ = 0.0;

  std::shared_ptr<tf2_ros::Buffer> buf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PoseCache>();
  node->initTf();
  rclcpp::spin(node);
  node->cleanup();
  rclcpp::shutdown();
  return 0;
}
