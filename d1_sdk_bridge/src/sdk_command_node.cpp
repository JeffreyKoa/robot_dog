#include "d1_sdk_bridge/sdk_command_node.hpp"
#include "d1_sdk_bridge/d1_utils.hpp"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>

SDKCmdNode::SDKCmdNode(const rclcpp::NodeOptions &options)
    : Node("user_command_node", options), running_(true) {
  // param.yaml 已声明的参数不可重复 declare（否则抛 ParameterAlreadyDeclaredException 崩溃）
  if (!this->has_parameter("max_linear_velocity")) {
    this->declare_parameter("max_linear_velocity", 2.0);
  }
  if (!this->has_parameter("max_angular_velocity")) {
    this->declare_parameter("max_angular_velocity", 1.0);
  }
  if (!this->has_parameter("cmd_vel_topic")) {
    this->declare_parameter("cmd_vel_topic", "cmd_vel_nav");
  }
  if (!this->has_parameter("fsm_mode")) {
    this->declare_parameter("fsm_mode", "loco");
  }
  if (!this->has_parameter("cmd_vel_timeout_sec")) {
    this->declare_parameter("cmd_vel_timeout_sec", 0.5);
  }
  if (!this->has_parameter("forward_zone_enable")) {
    this->declare_parameter("forward_zone_enable", true);
  }
  if (!this->has_parameter("forward_zone_topic")) {
    this->declare_parameter("forward_zone_topic", "odin1/forward_zone_state");
  }
  if (!this->has_parameter("forward_zone_timeout_sec")) {
    this->declare_parameter("forward_zone_timeout_sec", 1.5);
  }
  if (!this->has_parameter("slow_speed_far")) {
    this->declare_parameter("slow_speed_far", 0.20);
  }
  if (!this->has_parameter("slow_speed_mid")) {
    this->declare_parameter("slow_speed_mid", 0.14);
  }
  if (!this->has_parameter("slow_speed_near")) {
    this->declare_parameter("slow_speed_near", 0.10);
  }
  if (!this->has_parameter("sweep_zone_enable")) {
    this->declare_parameter("sweep_zone_enable", true);
  }
  if (!this->has_parameter("sweep_zone_topic")) {
    this->declare_parameter("sweep_zone_topic", "odin1/sweep_zone_state");
  }
  if (!this->has_parameter("odom_topic")) {
    this->declare_parameter("odom_topic", "odin1/odometry");
  }
  if (!this->has_parameter("latch_release_hold_sec")) {
    this->declare_parameter("latch_release_hold_sec", 0.8);
  }
  if (!this->has_parameter("latch_release_yaw_rad")) {
    this->declare_parameter("latch_release_yaw_rad", 0.4);
  }
  if (!this->has_parameter("latch_release_back_m")) {
    this->declare_parameter("latch_release_back_m", 0.05);
  }
  if (!this->has_parameter("latch_probe_delay_sec")) {
    this->declare_parameter("latch_probe_delay_sec", 5.0);
  }
  if (!this->has_parameter("latch_probe_time_sec")) {
    this->declare_parameter("latch_probe_time_sec", 3.0);
  }
  if (!this->has_parameter("latch_probe_dist_m")) {
    this->declare_parameter("latch_probe_dist_m", 0.30);
  }
  if (!this->has_parameter("latch_probe_speed")) {
    this->declare_parameter("latch_probe_speed", 0.06);
  }
  if (!this->has_parameter("latch_nav_turn_creep_enable")) {
    this->declare_parameter("latch_nav_turn_creep_enable", true);
  }
  if (!this->has_parameter("latch_nav_turn_creep_speed")) {
    this->declare_parameter("latch_nav_turn_creep_speed", 0.06);
  }
  if (!this->has_parameter("latch_nav_turn_creep_wz_min")) {
    this->declare_parameter("latch_nav_turn_creep_wz_min", 0.12);
  }
  if (!this->has_parameter("straight_cruise_wz_deadband_enable")) {
    this->declare_parameter("straight_cruise_wz_deadband_enable", false);
  }
  if (!this->has_parameter("straight_cruise_wz_deadband_rad")) {
    this->declare_parameter("straight_cruise_wz_deadband_rad", 0.05);
  }
  if (!this->has_parameter("straight_cruise_min_vx")) {
    this->declare_parameter("straight_cruise_min_vx", 0.10);
  }
  if (!this->has_parameter("cmd_vel_log_period_sec")) {
    this->declare_parameter("cmd_vel_log_period_sec", 0.0);
  }
  // 2026-12-07 路线A:探试退避 + /scan_360 净空选向脱困(对标 ONS2 stuck_escape)
  if (!this->has_parameter("probe_backoff_base_sec")) {
    this->declare_parameter("probe_backoff_base_sec", 5.0);
  }
  if (!this->has_parameter("probe_backoff_max_sec")) {
    this->declare_parameter("probe_backoff_max_sec", 20.0);
  }
  if (!this->has_parameter("scan360_enable")) {
    this->declare_parameter("scan360_enable", true);
  }
  if (!this->has_parameter("scan360_topic")) {
    this->declare_parameter("scan360_topic", "odin1/scan_360");
  }
  if (!this->has_parameter("rotate_clearance_m")) {
    this->declare_parameter("rotate_clearance_m", 0.5);
  }
  if (!this->has_parameter("escape_back_speed")) {
    this->declare_parameter("escape_back_speed", 0.12);
  }
  if (!this->has_parameter("escape_back_max_m")) {
    this->declare_parameter("escape_back_max_m", 0.8);
  }
  if (!this->has_parameter("escape_angular_speed")) {
    this->declare_parameter("escape_angular_speed", 0.30);
  }
  // 2026-12-07 修复:净空选向方向滞回(对称场景防震荡)
  if (!this->has_parameter("escape_dir_hold_sec")) {
    this->declare_parameter("escape_dir_hold_sec", 2.0);
  }
  if (!this->has_parameter("escape_dir_deadband_m")) {
    this->declare_parameter("escape_dir_deadband_m", 0.15);
  }
  this->get_parameter("max_linear_velocity", max_linear_vel_);
  this->get_parameter("max_angular_velocity", max_angular_vel_);
  this->get_parameter("cmd_vel_timeout_sec", cmd_vel_timeout_sec_);
  this->get_parameter("forward_zone_enable", forward_zone_enable_);
  this->get_parameter("forward_zone_timeout_sec", forward_zone_timeout_sec_);
  this->get_parameter("slow_speed_far", slow_speed_far_);
  this->get_parameter("slow_speed_mid", slow_speed_mid_);
  this->get_parameter("slow_speed_near", slow_speed_near_);
  this->get_parameter("sweep_zone_enable", sweep_zone_enable_);
  this->get_parameter("latch_release_hold_sec", latch_release_hold_sec_);
  this->get_parameter("latch_release_yaw_rad", latch_release_yaw_rad_);
  this->get_parameter("latch_release_back_m", latch_release_back_m_);
  this->get_parameter("latch_probe_delay_sec", latch_probe_delay_sec_);
  this->get_parameter("latch_probe_time_sec", latch_probe_time_sec_);
  this->get_parameter("latch_probe_dist_m", latch_probe_dist_m_);
  this->get_parameter("latch_probe_speed", latch_probe_speed_);
  this->get_parameter("latch_nav_turn_creep_enable", latch_nav_turn_creep_enable_);
  this->get_parameter("latch_nav_turn_creep_speed", latch_nav_turn_creep_speed_);
  this->get_parameter("latch_nav_turn_creep_wz_min", latch_nav_turn_creep_wz_min_);
  this->get_parameter("straight_cruise_wz_deadband_enable", straight_cruise_wz_deadband_enable_);
  this->get_parameter("straight_cruise_wz_deadband_rad", straight_cruise_wz_deadband_rad_);
  this->get_parameter("straight_cruise_min_vx", straight_cruise_min_vx_);
  this->get_parameter("cmd_vel_log_period_sec", cmd_vel_log_period_sec_);
  this->get_parameter("probe_backoff_base_sec", probe_backoff_base_sec_);
  this->get_parameter("probe_backoff_max_sec", probe_backoff_max_sec_);
  this->get_parameter("scan360_enable", scan360_enable_);
  this->get_parameter("rotate_clearance_m", rotate_clearance_m_);
  this->get_parameter("escape_back_speed", escape_back_speed_);
  this->get_parameter("escape_back_max_m", escape_back_max_m_);
  this->get_parameter("escape_angular_speed", escape_angular_speed_);
  this->get_parameter("escape_dir_hold_sec", escape_dir_hold_sec_);
  this->get_parameter("escape_dir_deadband_m", escape_dir_deadband_m_);
  std::string scan360_topic;
  this->get_parameter("scan360_topic", scan360_topic);
  std::string forward_zone_topic;
  this->get_parameter("forward_zone_topic", forward_zone_topic);
  std::string sweep_zone_topic;
  this->get_parameter("sweep_zone_topic", sweep_zone_topic);
  std::string odom_topic;
  this->get_parameter("odom_topic", odom_topic);
  last_forward_zone_time_ = this->now();
  last_sweep_zone_time_ = last_forward_zone_time_;
  last_cmd_vel_log_time_ = last_forward_zone_time_;
  std::string cmd_vel_topic;
  this->get_parameter("cmd_vel_topic", cmd_vel_topic);
  // D1 为轮式/轮足 loco；厂商构型含 biped（双轮足）与 quadruped（四轮足），均支持平地运动。
  // 导航层只下发 twist(vx, wz)；左右轮速由运控合成。不做 transform_down（会趴下进入 idle）。
  this->get_parameter("fsm_mode", current_fsm_state_);

  // 初始化发布器
  user_command_publisher_ = this->create_publisher<ddt_msgs::msg::UserCommand>(
      "command/user_command",
      rclcpp::QoS(rclcpp::KeepLast(10))
          .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL));
  nav_safety_blocked_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
      "odin1/nav_safety_blocked", rclcpp::QoS(1).reliable().transient_local());

  cmd_vel_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic, rclcpp::SystemDefaultsQoS(),
      std::bind(&SDKCmdNode::convertCmdVel, this, std::placeholders::_1));

  if (forward_zone_enable_) {
    forward_zone_subscription_ = this->create_subscription<std_msgs::msg::UInt8>(
        forward_zone_topic, rclcpp::QoS(1),
        std::bind(&SDKCmdNode::forwardZoneCallback, this, std::placeholders::_1));
    if (sweep_zone_enable_) {
      sweep_zone_subscription_ = this->create_subscription<std_msgs::msg::UInt8>(
          sweep_zone_topic, rclcpp::QoS(1),
          std::bind(&SDKCmdNode::sweepZoneCallback, this, std::placeholders::_1));
    }
    odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::QoS(5),
        std::bind(&SDKCmdNode::odomCallback, this, std::placeholders::_1));
    if (scan360_enable_) {
      scan360_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
          scan360_topic, rclcpp::SensorDataQoS(),
          std::bind(&SDKCmdNode::scan360Callback, this, std::placeholders::_1));
    }
    RCLCPP_INFO(
        this->get_logger(),
        "forward_zone limiter enabled: topic=%s tiers=[%.2f/%.2f/%.2f] timeout=%.2fs "
        "sweep_topic=%s odom_topic=%s latch=(hold=%.2fs yaw=%.2f back=%.2fm "
        "probe_delay=%.1fs probe=%.1fs/%.2fm@%.2f) "
        "escape=(scan360=%s rot>=%.2fm back=%.2f@%.2fm max=%.2fm backoff=%.1f/%.1fs) "
        "cmd_vel_log=%.1fs",
        forward_zone_topic.c_str(), slow_speed_far_, slow_speed_mid_, slow_speed_near_,
        forward_zone_timeout_sec_,
        sweep_zone_enable_ ? sweep_zone_topic.c_str() : "disabled", odom_topic.c_str(),
        latch_release_hold_sec_, latch_release_yaw_rad_, latch_release_back_m_,
        latch_probe_delay_sec_, latch_probe_time_sec_, latch_probe_dist_m_, latch_probe_speed_,
        scan360_enable_ ? scan360_topic.c_str() : "disabled",
        rotate_clearance_m_, escape_back_speed_, escape_angular_speed_, escape_back_max_m_,
        probe_backoff_base_sec_, probe_backoff_max_sec_,
        cmd_vel_log_period_sec_);
  }

  // 初始化控制变量
  current_command_.twist.linear.x = 0.0;
  current_command_.twist.linear.y = 0.0;
  current_command_.twist.linear.z = 0.0;
  current_command_.twist.angular.x = 0.0;
  current_command_.twist.angular.y = 0.0;
  current_command_.twist.angular.z = 0.0;
  last_cmd_vel_time_ = this->now();

  // 初始化姿态
  updatePose(0.0, 0.0); // 水平姿态

  // 启动控制命令发布定时器
  auto period = std::chrono::duration<double>(0.05); // 20Hz
  timer_ = this->create_wall_timer(
      period, std::bind(&SDKCmdNode::controlTimerCallback, this));

  RCLCPP_INFO(
      this->get_logger(), "SDK Command Node init! cmd_vel topic: %s, fsm: %s",
      cmd_vel_topic.c_str(), current_fsm_state_.c_str());
}

SDKCmdNode::~SDKCmdNode() {
  running_ = false;
  RCLCPP_INFO(this->get_logger(), "SDK Command Node shutting down.");
}

void SDKCmdNode::controlTimerCallback() {
  std::lock_guard<std::mutex> lock(control_mutex_);
  const rclcpp::Time now = this->now();

  // Nav2 断流时必须停走，不能无限重复最后一帧速度（导航契约安全项）。
  const double cmd_vel_age_sec = (now - last_cmd_vel_time_).seconds();
  const bool cmd_vel_stale = cmd_vel_age_sec > cmd_vel_timeout_sec_;
  if (cmd_vel_stale) {
    current_command_.twist.linear.x = 0.0;
    current_command_.twist.linear.y = 0.0;
    current_command_.twist.linear.z = 0.0;
    current_command_.twist.angular.x = 0.0;
    current_command_.twist.angular.y = 0.0;
    current_command_.twist.angular.z = 0.0;
  }

  auto cmd_msg = std::make_unique<ddt_msgs::msg::UserCommand>();
  cmd_msg->twist = current_command_.twist;
  const double vx_effective = cmd_msg->twist.linear.x;
  const double wz_effective = cmd_msg->twist.angular.z;
  applyForwardZoneLimit(cmd_msg->twist, now);
  const bool nav_safety_blocked = !cmd_vel_stale && vx_effective > 0.01 &&
    std::abs(cmd_msg->twist.linear.x) <= 0.01;
  std_msgs::msg::Bool safety_state;
  safety_state.data = nav_safety_blocked;
  nav_safety_blocked_publisher_->publish(safety_state);
  if (cmd_vel_stale) {
    last_safety_reason_ = "cmd_vel_timeout";
  }

  // 与 5Hz Nav2 controller 周期对齐，记录速度链输入/输出和主安全原因。
  if (cmd_vel_log_period_sec_ > 0.0 &&
      (now - last_cmd_vel_log_time_).seconds() >= cmd_vel_log_period_sec_) {
    last_cmd_vel_log_time_ = now;
    RCLCPP_INFO(
        this->get_logger(),
        "cmd_vel in=(%.3f, %.3f) last_rx=(%.3f, %.3f) age=%.3fs "
        "effective=(%.3f, %.3f) out=(%.3f, %.3f) zone=%u sweep=%u "
        "latch=%d probe=%d safety_blocked=%d cmd_stale=%d reason=%s",
        vx_effective, wz_effective, last_cmd_vel_rx_linear_x_, last_cmd_vel_rx_angular_z_,
        std::max(0.0, cmd_vel_age_sec), vx_effective, wz_effective,
        cmd_msg->twist.linear.x, cmd_msg->twist.angular.z,
        static_cast<unsigned>(forward_zone_state_),
        static_cast<unsigned>(sweep_zone_state_),
        latch_active_ ? 1 : 0, latch_probe_active_ ? 1 : 0,
        nav_safety_blocked ? 1 : 0, cmd_vel_stale ? 1 : 0,
        last_safety_reason_.c_str());
  }

  cmd_msg->pose = current_command_.pose;
  cmd_msg->fsm_mode = current_fsm_state_;
  cmd_msg->header.stamp = this->get_clock()->now();
  cmd_msg->header.frame_id = "cmd";

  user_command_publisher_->publish(std::move(cmd_msg));
}

void SDKCmdNode::updatePose(double pitch_deg, double roll_deg) {
  auto pitch_cmd = d1_utils::pitchToQuaternion(pitch_deg);
  auto roll_cmd = d1_utils::rollToQuaternion(roll_deg);
  auto body_pose = d1_utils::multiplyQuaternions(pitch_cmd, roll_cmd);

  current_command_.pose.position.x = body_pose.x;
  current_command_.pose.position.y = body_pose.y;
  current_command_.pose.position.z = body_pose.z;
  current_command_.pose.orientation.w = body_pose.w;
}
void SDKCmdNode::resetControlParams() {
  current_command_.twist.linear.x = 0.0;
  current_command_.twist.linear.y = 0.0;
  current_command_.twist.angular.z = 0.0;
}
void SDKCmdNode::forwardZoneCallback(const std_msgs::msg::UInt8::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(control_mutex_);
  forward_zone_state_ = msg->data;
  has_received_forward_zone_ = true;
  last_forward_zone_time_ = this->now();
  if (forward_zone_stale_logged_) {
    forward_zone_stale_logged_ = false;
    RCLCPP_INFO(this->get_logger(), "forward_zone topic recovered (state=%u)",
                static_cast<unsigned>(forward_zone_state_));
  }
}

void SDKCmdNode::sweepZoneCallback(const std_msgs::msg::UInt8::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(control_mutex_);
  sweep_zone_state_ = msg->data;
  has_received_sweep_zone_ = true;
  last_sweep_zone_time_ = this->now();
  if (sweep_stale_logged_) {
    sweep_stale_logged_ = false;
    RCLCPP_INFO(this->get_logger(), "sweep_zone topic recovered (state=%u)",
                static_cast<unsigned>(sweep_zone_state_));
  }
}

void SDKCmdNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(control_mutex_);
  current_pos_ = msg->pose.pose.position;
  const auto & q = msg->pose.pose.orientation;
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  current_yaw_ = std::atan2(siny, cosy);
  has_odom_ = true;
  // 2026-12-07 修复:闭锁若在里程计首帧前建立(启动竞态),逃逸判据引用永久失效;
  // 首帧 odom 到达时回填引用,恢复"转向/后退即释放"能力。
  if (latch_active_ && !latch_has_yaw0_ && !latch_has_pos0_) {
    latch_has_yaw0_ = true;
    latch_has_pos0_ = true;
    latch_yaw0_ = current_yaw_;
    latch_pos0_ = current_pos_;
    RCLCPP_INFO(this->get_logger(), "latch 逃逸判据已回填(首帧 odom) yaw=%.2f", current_yaw_);
  }
}

// /scan_360 净空统计(2026-12-07 路线A):按机器人前半球左[0,90°]/右[-90°,0]/后三扇区取最小距离。
// sliding_map 输出 inf=空旷;某扇区无有限回波 -> 保持大值 -> 视为净空。
void SDKCmdNode::scan360Callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (msg->angle_increment <= 0.0 || msg->ranges.empty()) {
    return;
  }
  float fl = 1e9f, fr = 1e9f, re = 1e9f;
  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const float r = msg->ranges[i];
    if (!std::isfinite(r)) {
      continue;
    }
    const double a = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
    if (a >= 0.0 && a <= M_PI_2) {
      fl = std::min(fl, r);
    } else if (a >= -M_PI_2 && a < 0.0) {
      fr = std::min(fr, r);
    } else {
      re = std::min(re, r);
    }
  }
  std::lock_guard<std::mutex> lock(control_mutex_);
  front_left_clear_ = fl;
  front_right_clear_ = fr;
  rear_clear_ = re;
  has_scan360_ = true;
  last_scan360_time_ = this->now();
}

// 动态障碍探试退避(2026-12-07 路线A):连续失败按 base*2^n 指数退避,封顶 probe_backoff_max_sec;
// 失败 0 次时等于 latch_probe_delay_sec 的 5s,行为向后兼容。
double SDKCmdNode::probeDelaySec() const
{
  const int shift = std::min(probe_fail_count_, 4);
  return std::min(probe_backoff_base_sec_ * (1 << shift), probe_backoff_max_sec_);
}

// 扫掠环锁定时的脱困(2026-12-07 路线A,对标 ONS2 stuck_escape):
// 收到转向请求时按 /scan_360 净空选向——前半球两象限+后向均 >= rotate_clearance_m 才向更宽侧
// 受控转向(原地转动扫掠半径 ~0.45m < 阈值,扫掠环障碍在身后侧不会卷入);
// 净空不足不硬转,改直退(escape_back_speed),后向净空 + 单次闭锁累计后退距离(escape_back_max_m)
// 双保护。无转向请求(如 BT BackUp 直退)时维持转向闭锁,后退正常透传。
void SDKCmdNode::applySweepEscape(geometry_msgs::msg::Twist & twist,
                                  const rclcpp::Time & now)
{
  const double wz_req = twist.angular.z;
  if (std::abs(wz_req) < 1e-4) {
    twist.angular.z = 0.0;
    return;
  }
  const bool scan360_fresh = scan360_enable_ && has_scan360_ &&
    (now - last_scan360_time_).seconds() <= 1.0;
  if (!scan360_fresh) {
    twist.angular.z = 0.0;  // 无净空数据:保持原闭锁(安全默认)
    return;
  }
  const bool rot_ok = front_left_clear_ >= rotate_clearance_m_ &&
    front_right_clear_ >= rotate_clearance_m_ &&
    rear_clear_ >= rotate_clearance_m_;
  if (rot_ok) {
    // 方向滞回(2026-12-07 修复):两侧净空对称时"更宽侧"随转动交替翻转 -> 原地来回打转
    // (实测 yaw -0.56~+0.99 持续震荡)。方向在闭锁期内保持,仅当超过保持期且两侧
    // 差异超死区才改向。
    const double fl = front_left_clear_;
    const double fr = front_right_clear_;
    if (!escape_dir_set_ ||
        (now - escape_dir_time_).seconds() >= escape_dir_hold_sec_) {
      const double diff = fl - fr;
      if (!escape_dir_set_ || std::abs(diff) >= escape_dir_deadband_m_) {
        escape_dir_ = (diff >= 0.0) ? 1.0 : -1.0;
        escape_dir_set_ = true;
        escape_dir_time_ = now;
      }
    }
    twist.angular.z = escape_dir_ * std::min(std::abs(wz_req), escape_angular_speed_);
    return;
  }
  // 净空不足:不硬转,直退(后方净空 + 累计距离双保护)
  twist.angular.z = 0.0;
  if (rear_clear_ >= rotate_clearance_m_ && escape_reverse_dist_ < escape_back_max_m_) {
    // 2026-12-07 修复:last_escape_reverse_time_ 默认构造为 ROS 时间源,首帧与节点时钟
    // (SYSTEM)相减会抛"different time sources [1 != 2]"崩进程;未赋值前跳过累计,只赋值。
    if (escape_reverse_active_ && last_escape_reverse_time_.nanoseconds() != 0) {
      const double dt = (now - last_escape_reverse_time_).seconds();
      if (dt > 0.0 && dt < 1.0) {
        escape_reverse_dist_ += escape_back_speed_ * dt;
      }
    }
    twist.linear.x = -escape_back_speed_;
    escape_reverse_active_ = true;
    last_escape_reverse_time_ = now;
  } else {
    escape_reverse_active_ = false;
  }
}

double SDKCmdNode::angleDiff(double a, double b) const {
  static constexpr double kPi = 3.14159265358979323846;
  double d = a - b;
  while (d > kPi) d -= 2.0 * kPi;
  while (d < -kPi) d += 2.0 * kPi;
  return d;
}

void SDKCmdNode::applyForwardZoneLimit(geometry_msgs::msg::Twist & twist,
                                         const rclcpp::Time & now) {
  if (!forward_zone_enable_) {
    last_safety_reason_ = "safety_disabled";
    return;
  }

  // 协议: 0=CLEAR, 1=FAR, 2=MID, 3=NEAR, 4=STOP_FWD(与 pointcloud_filter 约定一致)
  static constexpr uint8_t ZONE_FAR = 1;
  static constexpr uint8_t ZONE_MID = 2;
  static constexpr uint8_t ZONE_NEAR = 3;
  static constexpr uint8_t ZONE_STOP_FWD = 4;

  const bool forward_zone_stale = has_received_forward_zone_ &&
    (now - last_forward_zone_time_).seconds() > forward_zone_timeout_sec_;
  const bool sweep_zone_stale = sweep_zone_enable_ && has_received_sweep_zone_ &&
    (now - last_sweep_zone_time_).seconds() > forward_zone_timeout_sec_;

  // 限速/扫掠闭锁:断流 fail-closed(只封运动,不伪造永久障碍)
  uint8_t effective_zone = forward_zone_state_;
  if (forward_zone_stale) {
    effective_zone = ZONE_STOP_FWD;
    if (!forward_zone_stale_logged_) {
      forward_zone_stale_logged_ = true;
      RCLCPP_WARN(
          this->get_logger(),
          "forward_zone topic stale > %.2fs: blocking forward linear.x while keeping turning/reverse",
          forward_zone_timeout_sec_);
    }
  }

  bool effective_sweep = (sweep_zone_state_ != 0);
  if (sweep_zone_stale) {
    effective_sweep = true;
    if (!sweep_stale_logged_) {
      sweep_stale_logged_ = true;
      RCLCPP_WARN(
          this->get_logger(),
          "sweep_zone topic stale > %.2fs: blocking forward+turning while keeping reverse",
          forward_zone_timeout_sec_);
    }
  }

  // latch 维持/建立只看「新鲜」分区状态;断流不把 stale 当成障碍仍在(否则 filter 死后永锁)
  const bool live_stop_or_sweep =
    (!forward_zone_stale && forward_zone_state_ >= ZONE_STOP_FWD) ||
    (!sweep_zone_stale && sweep_zone_state_ != 0);

  // ---- 停止闭锁(盲区防解锁) ----
  // STOP_FWD/SWEEP 触发即闭锁前向;闭锁期间前向保持封锁,不能因点云"看不见"而解锁。
  // 2026-12-07 修复:fail-closed 默认值(zone=4/sweep=1)在首条真实消息到达前即可触发闭锁,
  // 若此时里程计未到,逃逸判据引用失效 -> 永久闭锁(实测启动 0.06s 即 ENGAGED,原地打转)。
  // 闭锁建立要求已收到过真实 zone/sweep 消息;未收到前 fail-closed 仍封运动(只是不建 latch)。
  if (!latch_active_ && has_received_forward_zone_ && has_received_sweep_zone_ &&
      live_stop_or_sweep) {
    latch_active_ = true;
    latch_has_yaw0_ = has_odom_;
    latch_has_pos0_ = has_odom_;
    latch_yaw0_ = current_yaw_;
    latch_pos0_ = current_pos_;
    latch_clear_since_ = now;
    latch_probe_active_ = false;
    escape_reverse_dist_ = 0.0;
    escape_reverse_active_ = false;
    escape_dir_set_ = false;
    RCLCPP_INFO(
        this->get_logger(),
        "forward_zone latch ENGAGED (zone=%u sweep=%u)",
        static_cast<unsigned>(forward_zone_state_),
        (sweep_zone_state_ != 0) ? 1 : 0);
  }

  if (latch_active_) {
    if (live_stop_or_sweep) {
      latch_clear_since_ = now;  // 新鲜分区仍报障:持续闭锁
    } else {
      const double dt_clear = (now - latch_clear_since_).seconds();
      bool escape = false;
      if (latch_has_yaw0_ && has_odom_) {
        escape = std::abs(angleDiff(current_yaw_, latch_yaw0_)) >= latch_release_yaw_rad_;
      }
      if (!escape && latch_has_pos0_ && has_odom_) {
        // 后退判据:沿初始朝向的位移为负(倒车脱困)
        const double dx = current_pos_.x - latch_pos0_.x;
        const double dy = current_pos_.y - latch_pos0_.y;
        const double fwd = dx * std::cos(latch_yaw0_) + dy * std::sin(latch_yaw0_);
        escape = (fwd <= -latch_release_back_m_);
      }

      if (latch_probe_active_) {
        // 缓爬探试:限速 0.06 缓慢前探,期间重新触发 STOP/SWEEP 则回闭锁
        if (live_stop_or_sweep) {
          latch_probe_active_ = false;
          latch_clear_since_ = now;
          if (probe_fail_count_ < 1000) {
            ++probe_fail_count_;  // 探试失败计数 -> 指数退避(2026-12-07 路线A)
          }
        } else {
          const double probe_elapsed = (now - latch_probe_start_).seconds();
          double probe_dist = 0.0;
          if (latch_has_pos0_ && has_odom_) {
            probe_dist = std::hypot(current_pos_.x - latch_probe_pos0_.x,
                                    current_pos_.y - latch_probe_pos0_.y);
          }
          if (probe_elapsed >= latch_probe_time_sec_ || probe_dist >= latch_probe_dist_m_) {
            latch_probe_active_ = false;
            latch_active_ = false;
            probe_fail_count_ = 0;
            escape_reverse_dist_ = 0.0;
            escape_reverse_active_ = false;
            escape_dir_set_ = false;
            RCLCPP_INFO(this->get_logger(),
                        "forward_zone latch RELEASED after creep probe (%.1fs/%.2fm)",
                        probe_elapsed, probe_dist);
          }
        }
      } else if (dt_clear >= latch_release_hold_sec_ &&
                 !forward_zone_stale && forward_zone_state_ <= ZONE_FAR &&
                 !sweep_zone_stale && sweep_zone_state_ == 0) {
        if (escape) {
          latch_active_ = false;
          probe_fail_count_ = 0;
          escape_reverse_dist_ = 0.0;
          escape_reverse_active_ = false;
          escape_dir_set_ = false;
          RCLCPP_INFO(this->get_logger(), "forward_zone latch RELEASED (escape maneuver)");
        } else if (dt_clear >= probeDelaySec()) {
          latch_probe_active_ = true;
          latch_probe_start_ = now;
          latch_probe_pos0_ = current_pos_;
          RCLCPP_INFO(this->get_logger(),
                      "forward_zone latch -> CREEP PROBE (%.1fs clear, no escape evidence)",
                      dt_clear);
        }
      }
    }
  }

  // ---- 限速执行 ----
  // 转向冻结跟随实时扫掠环(带滤波侧 0.3s hold),不参与闭锁——保证"倒车→转向绕行"可用。
  if (effective_sweep) {
    applySweepEscape(twist, now);
  }
  if (latch_active_) {
    if (latch_probe_active_) {
      // 探试:允许转向,前向仅限爬行
      if (twist.linear.x > latch_probe_speed_) {
        twist.linear.x = latch_probe_speed_;
      }
    } else if (twist.linear.x > 0.0) {
      // 闭锁:默认禁前进;净空且大角速度跟线时允许微速(与 creep probe 同量级),减轻 progress 误杀
      const bool creep_turn =
        latch_nav_turn_creep_enable_ && !effective_sweep && !forward_zone_stale &&
        effective_zone <= ZONE_FAR && std::abs(twist.angular.z) >= latch_nav_turn_creep_wz_min_;
      if (creep_turn) {
        twist.linear.x = std::min(twist.linear.x, latch_nav_turn_creep_speed_);
      } else {
        twist.linear.x = 0.0;
      }
    }
  } else if (effective_zone == ZONE_FAR) {
    if (twist.linear.x > slow_speed_far_) twist.linear.x = slow_speed_far_;
  } else if (effective_zone == ZONE_MID) {
    if (twist.linear.x > slow_speed_mid_) twist.linear.x = slow_speed_mid_;
  } else if (effective_zone == ZONE_NEAR) {
    if (twist.linear.x > slow_speed_near_) twist.linear.x = slow_speed_near_;
  } else if (effective_zone >= ZONE_STOP_FWD) {
    // 非闭锁路径(理论上 STOP 即闭锁):仅封前进,保留转向/后退
    if (twist.linear.x > 0.0) {
      twist.linear.x = 0.0;
    }
  }

  // 可选的直行小角速度固定扣减试验项，默认关闭；开启时仅限净空、非闭锁状态。
  if (straight_cruise_wz_deadband_enable_ && twist.linear.x > straight_cruise_min_vx_ &&
      !latch_active_ && !latch_probe_active_ && !effective_sweep &&
      effective_zone <= ZONE_FAR && !forward_zone_stale && !sweep_zone_stale) {
    const double wz = twist.angular.z;
    const double db = straight_cruise_wz_deadband_rad_;
    if (std::abs(wz) <= db) {
      twist.angular.z = 0.0;
    } else {
      twist.angular.z = std::copysign(std::abs(wz) - db, wz);
    }
  }

  if (effective_zone != last_effective_zone_) {
    RCLCPP_INFO(this->get_logger(), "forward_zone limit %u -> %u (sweep=%u latch=%d probe=%d)",
                static_cast<unsigned>(last_effective_zone_),
                static_cast<unsigned>(effective_zone), effective_sweep ? 1 : 0,
                latch_active_ ? 1 : 0, latch_probe_active_ ? 1 : 0);
    last_effective_zone_ = effective_zone;
  }

  if (!has_received_forward_zone_ || !has_received_sweep_zone_) {
    last_safety_reason_ = "zone_uninitialized";
  } else if (sweep_zone_stale) {
    last_safety_reason_ = "sweep_stale";
  } else if (sweep_zone_state_ != 0) {
    last_safety_reason_ = "sweep_zone";
  } else if (forward_zone_stale) {
    last_safety_reason_ = "forward_zone_stale";
  } else if (forward_zone_state_ >= ZONE_STOP_FWD) {
    last_safety_reason_ = "stop_fwd";
  } else if (latch_probe_active_) {
    last_safety_reason_ = "latch_probe";
  } else if (latch_active_) {
    last_safety_reason_ = "latch_hold";
  } else if (effective_zone == ZONE_FAR) {
    last_safety_reason_ = "zone_far";
  } else if (effective_zone == ZONE_MID) {
    last_safety_reason_ = "zone_mid";
  } else if (effective_zone == ZONE_NEAR) {
    last_safety_reason_ = "zone_near";
  } else {
    last_safety_reason_ = "clear";
  }
}

void SDKCmdNode::convertCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(control_mutex_);
  last_cmd_vel_time_ = this->now();
  last_cmd_vel_rx_linear_x_ = msg->linear.x;
  last_cmd_vel_rx_angular_z_ = msg->angular.z;
  current_command_.twist.linear.x =
      std::clamp(msg->linear.x, -max_linear_vel_, max_linear_vel_);
  current_command_.twist.linear.y =
      std::clamp(msg->linear.y, -max_linear_vel_, max_linear_vel_);
  current_command_.twist.linear.z = msg->linear.z;
  current_command_.twist.angular.x = msg->angular.x;
  current_command_.twist.angular.y = msg->angular.y;
  current_command_.twist.angular.z =
      std::clamp(msg->angular.z, -max_angular_vel_, max_angular_vel_);
}
