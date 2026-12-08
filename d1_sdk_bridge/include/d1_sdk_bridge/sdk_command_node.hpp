#ifndef SDK_COMMAND_NODE_HPP
#define SDK_COMMAND_NODE_HPP

// #include "d1_utils/topic_names.hpp"
#include <cstdint>
#include <string>

#include "ddt_msgs/msg/user_command.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include <atomic>
#include <fcntl.h>
#include <mutex>
#include <termios.h>
#include <thread>
#include <unistd.h>

class SDKCmdNode : public rclcpp::Node {
public:
  explicit SDKCmdNode(const rclcpp::NodeOptions &options);
  ~SDKCmdNode();

private:
  // 定时器回调函数，用于发布当前控制命令
  void controlTimerCallback();

  // 更新姿态
  void updatePose(double pitch_deg, double roll_deg);

  // 重置控制参数

  void resetControlParams();
  void convertCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void forwardZoneCallback(const std_msgs::msg::UInt8::SharedPtr msg);
  void sweepZoneCallback(const std_msgs::msg::UInt8::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void scan360Callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void applyForwardZoneLimit(geometry_msgs::msg::Twist & twist, const rclcpp::Time & now);
  void applySweepEscape(geometry_msgs::msg::Twist & twist, const rclcpp::Time & now);
  double probeDelaySec() const;
  double angleDiff(double a, double b) const;

  // 发布器
  rclcpp::Publisher<ddt_msgs::msg::UserCommand>::SharedPtr
      user_command_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr
      nav_safety_blocked_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr 
      cmd_vel_subscription_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr
      forward_zone_subscription_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr
      sweep_zone_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      odom_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      scan360_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;

  // 控制变量
  ddt_msgs::msg::UserCommand current_command_;
  std::string current_fsm_state_;

  // 速度链超时与限幅：断流后必须停走，不重复最后一帧速度
  rclcpp::Time last_cmd_vel_time_;
  double cmd_vel_timeout_sec_;
  // 保留最近接收值，避免 stale 清零后日志丢失上游原始命令。
  double last_cmd_vel_rx_linear_x_ = 0.0;
  double last_cmd_vel_rx_angular_z_ = 0.0;

  std::atomic<bool> running_;
  std::mutex control_mutex_;

  // 参数
  double max_linear_vel_;
  double max_angular_vel_;

  // 前向分区限速(2026-12-04 方案A;2026-12-04 分层安全重构)
  // 协议: 0=CLEAR, 1=FAR, 2=MID, 3=NEAR, 4=STOP_FWD
  bool forward_zone_enable_ = true;
  double forward_zone_timeout_sec_ = 1.5;
  double slow_speed_far_ = 0.20;
  double slow_speed_mid_ = 0.14;
  double slow_speed_near_ = 0.10;
  uint8_t forward_zone_state_ = 4;  // 2026-12-05 复审 P1-1: 首条消息前 fail-closed(STOP_FWD)
  bool has_received_forward_zone_ = false;
  bool forward_zone_stale_logged_ = false;
  uint8_t last_effective_zone_ = 0;
  rclcpp::Time last_forward_zone_time_;

  // 近身扫掠环(0/1): 环内有点 -> 禁前进+禁转向(仅保留后退)
  bool sweep_zone_enable_ = true;
  uint8_t sweep_zone_state_ = 1;  // 2026-12-05 复审 P1-1: 首条消息前 fail-closed(锁转)
  bool has_received_sweep_zone_ = false;
  bool sweep_stale_logged_ = false;
  rclcpp::Time last_sweep_zone_time_;

  // 停止闭锁(盲区防解锁): STOP_FWD/SWEEP 触发后,前向封锁不因"点数消失"直接解锁;
  // 需 CLEAR 持续 hold 且具备逃逸证据(已转向/已后退),或经缓爬探试确认无障碍才释放。
  // 注意: 转向冻结不参与闭锁,始终跟随实时扫掠环状态(障碍退出环即恢复转向,
  // 否则"倒车→原地转向绕行"的脱困序列会被闭锁卡死)。
  bool latch_active_ = false;
  bool latch_has_yaw0_ = false;
  bool latch_has_pos0_ = false;
  double latch_yaw0_ = 0.0;
  geometry_msgs::msg::Point latch_pos0_;
  rclcpp::Time latch_clear_since_;
  bool latch_probe_active_ = false;
  rclcpp::Time latch_probe_start_;
  geometry_msgs::msg::Point latch_probe_pos0_;
  double latch_release_hold_sec_ = 0.8;
  double latch_release_yaw_rad_ = 0.4;
  double latch_release_back_m_ = 0.15;  // 高于实测里程计漂移(~0.1m),低于 0.25m 恢复倒车距离
  double latch_probe_delay_sec_ = 5.0;
  double latch_probe_time_sec_ = 3.0;
  double latch_probe_dist_m_ = 0.30;
  double latch_probe_speed_ = 0.06;
  // 闭锁净空转弯微速(2026-12-07):前向分区已 CLEAR/FAR 且无极近障时,允许极小前进供 Nav2 累计 progress
  bool latch_nav_turn_creep_enable_ = true;
  double latch_nav_turn_creep_speed_ = 0.06;
  double latch_nav_turn_creep_wz_min_ = 0.12;

  // 直行小角速度固定扣减试验项；可能削弱 Nav2 路径修正，默认关闭。
  bool straight_cruise_wz_deadband_enable_ = false;
  double straight_cruise_wz_deadband_rad_ = 0.05;
  double straight_cruise_min_vx_ = 0.10;

  // 探试退避(2026-12-07 路线A):动态障碍反复逼近时指数退避,成功/逃逸即复位
  int probe_fail_count_ = 0;
  double probe_backoff_base_sec_ = 5.0;
  double probe_backoff_max_sec_ = 20.0;

  // /scan_360 净空选向脱困(2026-12-07 路线A,对标 ONS2 stuck_escape):
  // sweep 锁定时收到转向请求 -> 前半球(左/右象限)+后向净空均 >= rotate_clearance_m
  // 才向更宽侧受控转向;否则不硬转,改直退(escape_back_speed,限距 escape_back_max_m)。
  bool scan360_enable_ = true;
  double rotate_clearance_m_ = 0.5;
  double escape_back_speed_ = 0.12;
  double escape_back_max_m_ = 0.8;
  double escape_angular_speed_ = 0.30;
  bool has_scan360_ = false;
  rclcpp::Time last_scan360_time_;
  float front_left_clear_ = 1e9f;
  float front_right_clear_ = 1e9f;
  float rear_clear_ = 1e9f;
  double escape_reverse_dist_ = 0.0;
  bool escape_reverse_active_ = false;
  rclcpp::Time last_escape_reverse_time_;
  // 净空选向方向滞回(2026-12-07 修复对称场景震荡)
  double escape_dir_hold_sec_ = 2.0;
  double escape_dir_deadband_m_ = 0.15;
  double escape_dir_ = 1.0;
  bool escape_dir_set_ = false;
  rclcpp::Time escape_dir_time_;

  // 里程计(闭锁逃逸判据: 转向/后退)
  bool has_odom_ = false;
  double current_yaw_ = 0.0;
  geometry_msgs::msg::Point current_pos_;

  // cmd_vel 采样日志(P2-3 复核: 0=关闭)
  double cmd_vel_log_period_sec_ = 0.0;
  rclcpp::Time last_cmd_vel_log_time_;
  std::string last_safety_reason_ = "not_evaluated";
};

#endif // SDK_COMMAND_NODE_HPP
