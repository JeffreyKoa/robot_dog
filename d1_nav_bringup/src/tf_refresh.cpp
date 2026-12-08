#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace {

std::string defaultOdomTopic() {
  const char * raw = std::getenv("ROBOT_NS");
  if (!raw) {
    return "/odin1/odometry";
  }
  std::string ns(raw);
  while (!ns.empty() && ns.front() == '/') {
    ns.erase(ns.begin());
  }
  while (!ns.empty() && ns.back() == '/') {
    ns.pop_back();
  }
  if (ns.empty()) {
    return "/odin1/odometry";
  }
  return "/" + ns + "/odin1/odometry";
}

}  // namespace

/**
 * @brief 将 Odin 重定位发布的 odom->map 持续按当前时间戳刷新到 /tf（C++ 版）。
 *
 * 替代原 Python tf_refresh，消除在 Python 端反序列化高频腿关节 /tf 造成的 24~35% 单核占用。
 */
class TfRefresh : public rclcpp::Node {
public:
  TfRefresh() : Node("tf_refresh") {
    const double rate_hz = std::max(0.1, this->declare_parameter<double>("rate_hz", 10.0));
    odom_timeout_sec_ = this->declare_parameter<double>("odom_timeout_sec", 3.0);
    const std::string odom_topic =
      this->declare_parameter<std::string>("odom_topic", defaultOdomTopic());

    pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 10);

    sub_tf_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(50),
      std::bind(&TfRefresh::onTf, this, std::placeholders::_1));

    sub_tf_static_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(10).transient_local(),
      std::bind(&TfRefresh::onTf, this, std::placeholders::_1));

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(10),
      std::bind(&TfRefresh::onOdometry, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&TfRefresh::republish, this));

    RCLCPP_INFO(
      this->get_logger(), "TF 刷新桥启动(C++): odom->map %.1fHz, odometry=%s",
      rate_hz, odom_topic.c_str());
  }

private:
  void onTf(const tf2_msgs::msg::TFMessage::SharedPtr msg) {
    // 只筛选 odom->map，忽略海量腿关节变换，不做多余拷贝
    for (const auto & t : msg->transforms) {
      if (t.header.frame_id == "odom" && t.child_frame_id == "map") {
        map_tf_ = t;
        has_map_tf_ = true;
        if (!warned_captured_) {
          RCLCPP_INFO(this->get_logger(), "已捕获 Odin odom->map，开始持续刷新");
          warned_captured_ = true;
        }
      }
    }
  }

  void onOdometry(const nav_msgs::msg::Odometry::SharedPtr) {
    last_odom_time_ = this->now();
    has_odom_ = true;
  }

  void republish() {
    if (!has_map_tf_) {
      return;
    }
    const rclcpp::Time now = this->now();
    if (has_odom_ && (now - last_odom_time_).seconds() > odom_timeout_sec_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Odin odometry 停流,停止 TF 刷新(防止陈旧定位导航)");
      return;
    }
    if (!pub_) {
      const auto mono_now = std::chrono::steady_clock::now();
      if (mono_now < next_pub_recovery_) {
        return;
      }
      try {
        pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 10);
        RCLCPP_INFO(this->get_logger(), "TF publisher 已恢复");
      } catch (const std::exception & exc) {
        RCLCPP_WARN(this->get_logger(), "TF publisher 重建失败: %s", exc.what());
        next_pub_recovery_ = mono_now + std::chrono::seconds(1);
        return;
      }
    }
    try {
      tf2_msgs::msg::TFMessage out;
      out.transforms.push_back(map_tf_);
      out.transforms.back().header.stamp = now;
      pub_->publish(out);
    } catch (const std::exception & exc) {
      RCLCPP_WARN(this->get_logger(), "TF 发布异常，重建 publisher: %s", exc.what());
      pub_.reset();
      next_pub_recovery_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    }
  }

  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr pub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_tf_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_tf_static_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::TransformStamped map_tf_;
  bool has_map_tf_ = false;
  bool warned_captured_ = false;
  bool has_odom_ = false;
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  double odom_timeout_sec_ = 3.0;
  std::chrono::steady_clock::time_point next_pub_recovery_{};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TfRefresh>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
