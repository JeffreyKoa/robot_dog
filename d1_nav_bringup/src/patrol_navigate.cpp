// patrol_navigate —— 发送 NavigateThroughPoses 目标，供现场巡检（C++ 版）。
//
// 由 scripts/patrol_navigate.py 1:1 移植（2026-12-01）：
//   - 定位门禁（TF 新鲜且位置连续稳定 3s，超时 300s）+ 辅助旋转重定位
//   - 自动记录/恢复出发点 home_{stem}.yaml
//   - 逐点或整组执行、点间停顿、归位、loop
//   - 进度文件 /tmp/d1_patrol_progress.yaml（continue_patrol 续巡用）
//   - 续巡裁剪（进度优先 + 几何兜底）、定位丢失自动取消目标
// 位姿源优先订阅 pose_cache 发布的 /d1_nav/localized_pose（免订阅 73Hz+ /tf）。
// 退出码与 Python 版一致：0 成功 / 1 异常·action 不可用 / 2 目标未接受 /
// 3 定位超时 / 4 未成功(或 loop 结束) / 5 续巡已全部完成。

#include <action_msgs/msg/goal_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;
using GoalHandleNTP = rclcpp_action::ClientGoalHandle<NavigateThroughPoses>;
using BackUp = nav2_msgs::action::BackUp;

namespace {

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct NavigationFeedbackProgress {
  std::atomic<std::size_t> poses_remaining{0};
  std::atomic<bool> received{false};
};

// ---------------- 极小 YAML 子集解析（仅覆盖本节点产/读的文件格式） ----------------

std::string trim_str(const std::string & s) {
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) return "";
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::string strip_comment_and_quotes(const std::string & raw) {
  std::string out;
  char quote = '\0';
  for (size_t i = 0; i < raw.size(); ++i) {
    const char c = raw[i];
    if (quote) {
      if (c == quote) quote = '\0';
      out += c;
    } else {
      if (c == '\'' || c == '"') {
        quote = c;
        out += c;
      } else if (c == '#' && (i == 0 || std::isspace(static_cast<unsigned char>(raw[i - 1])))) {
        break;
      } else {
        out += c;
      }
    }
  }
  out = trim_str(out);
  if (out.size() >= 2 &&
      ((out.front() == '"' && out.back() == '"') ||
       (out.front() == '\'' && out.back() == '\''))) {
    out = out.substr(1, out.size() - 2);
  }
  return out;
}

bool parse_bool(const std::string & s) {
  const auto t = strip_comment_and_quotes(s);
  return t == "true" || t == "True" || t == "1";
}

bool set_waypoint_field(Waypoint & w, const std::string & key, const std::string & val) {
  try {
    if (key == "x") w.x = std::stod(val);
    else if (key == "y") w.y = std::stod(val);
    else if (key == "yaw") w.yaw = std::stod(val);
    else return false;
  } catch (const std::exception &) {
    return false;
  }
  return true;
}

bool split_kv(const std::string & s, std::string & key, std::string & val) {
  const auto c = s.find(':');
  if (c == std::string::npos) return false;
  key = strip_comment_and_quotes(s.substr(0, c));
  val = strip_comment_and_quotes(s.substr(c + 1));
  return !key.empty();
}

// 解析航点文件：所有顶层标量 + poses 列表
bool parse_waypoints(const std::string & path,
                     std::map<std::string, std::string> & scalars,
                     std::vector<Waypoint> & poses,
                     std::string & err) {
  std::ifstream f(path);
  if (!f.is_open()) {
    err = "无法打开航点文件 " + path;
    return false;
  }
  Waypoint cur;
  bool in_poses = false;
  bool in_item = false;
  std::string line;
  while (std::getline(f, line)) {
    const auto t = trim_str(line);
    if (t.empty() || t[0] == '#') continue;
    const bool indented = !line.empty() && (line[0] == ' ' || line[0] == '\t');
    if (t == "poses:" || (t.rfind("poses:", 0) == 0 && strip_comment_and_quotes(t.substr(6)).empty())) {
      if (in_item) { poses.push_back(cur); in_item = false; }
      in_poses = true;
      continue;
    }
    if (t.rfind("poses:", 0) == 0 && strip_comment_and_quotes(t.substr(6)) == "[]") {
      if (in_item) { poses.push_back(cur); in_item = false; }
      in_poses = false;
      continue;
    }
    if (in_poses) {
      if (t[0] == '-') {
        if (in_item) poses.push_back(cur);
        cur = Waypoint{};
        in_item = true;
        const std::string rest = trim_str(t.substr(1));
        std::string key, val;
        if (!rest.empty() && split_kv(rest, key, val) && !val.empty()) {
          set_waypoint_field(cur, key, val);
        }
        continue;
      }
      if (indented && in_item) {
        std::string key, val;
        if (split_kv(t, key, val) && !val.empty()) {
          set_waypoint_field(cur, key, val);
        }
        continue;
      }
      // 回到顶层缩进：结束 poses 列表，继续按顶层标量解析本行
      if (in_item) { poses.push_back(cur); in_item = false; }
      in_poses = false;
    }
    std::string key, val;
    if (split_kv(t, key, val) && !val.empty()) scalars[key] = val;
  }
  if (in_item) poses.push_back(cur);
  return true;
}

// 解析顶层标量 "key: value"（home/progress 文件）
std::map<std::string, std::string> parse_scalar_yaml(const std::string & path) {
  std::map<std::string, std::string> out;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    const auto t = trim_str(line);
    if (t.empty() || t[0] == '#') continue;
    std::string key, val;
    if (split_kv(t, key, val) && !val.empty()) out[key] = val;
  }
  return out;
}

double quaternion_to_yaw(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

void yaw_to_quaternion(double yaw, double & x, double & y, double & z, double & w) {
  x = 0.0;
  y = 0.0;
  z = std::sin(yaw / 2.0);
  w = std::cos(yaw / 2.0);
}

double planar_distance(const geometry_msgs::msg::PoseStamped & a,
                       const geometry_msgs::msg::PoseStamped & b) {
  return std::hypot(a.pose.position.x - b.pose.position.x,
                    a.pose.position.y - b.pose.position.y);
}

double waypoint_distance(const Waypoint & a, const Waypoint & b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

// 几何兜底裁剪（与 scripts/patrol_resume_util.py 稳健版一致）
// 返回 (1-based 起点序号, 裁剪后的航点)
std::pair<int, std::vector<Waypoint>> trim_poses_by_position(
    const std::vector<Waypoint> & poses, double px, double py, double radius) {
  const int n = static_cast<int>(poses.size());
  if (n == 0) return {0, {}};
  std::vector<double> dists(n);
  for (int i = 0; i < n; ++i) dists[i] = std::hypot(px - poses[i].x, py - poses[i].y);
  int nearest = 0;
  for (int i = 1; i < n; ++i) if (dists[i] < dists[nearest]) nearest = i;
  const int start = (dists[nearest] <= radius) ? (nearest + 1) : nearest;
  if (start >= n) return {0, {}};
  return {start + 1, std::vector<Waypoint>(poses.begin() + start, poses.end())};
}

double wall_time_sec() {
  using namespace std::chrono;
  return duration_cast<duration<double>>(system_clock::now().time_since_epoch()).count();
}

std::string sanitize_stem(const std::string & raw) {
  std::string out;
  for (char c : raw) {
    if (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_') out += c;
  }
  return out.empty() ? "site01" : out;
}

std::string strip_slashes(const char * raw) {
  std::string s = raw ? raw : "";
  while (!s.empty() && s.front() == '/') s.erase(s.begin());
  while (!s.empty() && s.back() == '/') s.pop_back();
  return s;
}

}  // namespace

class PatrolNavigate : public rclcpp::Node {
public:
  PatrolNavigate() : Node("patrol_navigate") {
    const std::string wf = this->declare_parameter<std::string>("waypoints_file", "");
    skip_localization_gate_ = this->declare_parameter<bool>("skip_localization_gate", false);
    resume_from_pose_ = this->declare_parameter<bool>("resume_from_pose", false);
    safety_replan_block_sec_ = std::max(
      0.1, this->declare_parameter<double>("safety_replan_block_sec", 2.0));
    safety_replan_cooldown_sec_ = std::max(
      0.0, this->declare_parameter<double>("safety_replan_cooldown_sec", 4.0));
    // ROS integer parameters are int64_t on Humble; narrow only after validating the int range.
    const std::int64_t safety_replan_max_attempts_param =
      this->declare_parameter<std::int64_t>("safety_replan_max_attempts", 3);
    if (safety_replan_max_attempts_param < 0 ||
        safety_replan_max_attempts_param > std::numeric_limits<int>::max()) {
      throw std::out_of_range(
        "safety_replan_max_attempts must be within [0, INT_MAX]");
    }
    safety_replan_max_attempts_ = static_cast<int>(safety_replan_max_attempts_param);
    std::string action_name = this->declare_parameter<std::string>("action_name", "");

    if (wf.empty()) {
      throw std::runtime_error("waypoints_file 参数必填");
    }
    waypoints_file_ = wf;

    std::string err;
    if (!parse_waypoints(wf, scalars_, all_poses_, err)) {
      throw std::runtime_error(err);
    }
    if (all_poses_.empty()) {
      throw std::runtime_error("航点为空，请先在控制台编辑并下发航点");
    }

    if (action_name.empty()) {
      const std::string nn = strip_slashes(std::getenv("ROBOT_NS"));
      action_name = nn.empty() ? "navigate_through_poses" : "/" + nn + "/navigate_through_poses";
    }
    action_name_ = action_name;

    // 命名空间感知话题/动作(2026-12-07 修复):nav2/pointcloud_filter/sdk 运行在 ROBOT_NS
    // 命名空间,本节点无命名空间;相对名会解析到根空间导致订阅/客户端静默失配
    // (到达守卫 C3 的 forward_zone/backup 此前一直静默失效,今日日志 0 次触发;目标被占
    // 外推的 costmap 订阅同理)。与 action_name 同一模式处理。
    const std::string ns_abs = strip_slashes(std::getenv("ROBOT_NS"));
    fz_topic_ = ns_abs.empty() ? "odin1/forward_zone_state"
                               : "/" + ns_abs + "/odin1/forward_zone_state";
    safety_block_topic_ = ns_abs.empty() ? "odin1/nav_safety_blocked"
                                         : "/" + ns_abs + "/odin1/nav_safety_blocked";
    backup_action_ = ns_abs.empty() ? "backup" : "/" + ns_abs + "/backup";
    std::string costmap_topic = scalar("goal_relocate_costmap_topic", "");
    if (costmap_topic.empty()) {
      costmap_topic = ns_abs.empty() ? "global_costmap/costmap_raw"
                                     : "/" + ns_abs + "/global_costmap/costmap_raw";
    }

    frame_id_ = scalar("frame_id", "map");
    loop_ = parse_bool(scalar("loop", "false"));
    return_home_ = parse_bool(scalar("return_home", "true"));
    goal_relocate_enable_ = parse_bool(scalar("goal_relocate_enable", "true"));
    progress_path_ = scalar("patrol_progress_file", "/tmp/d1_patrol_progress.yaml");
    route_sig_ = compute_waypoints_signature(all_poses_);

    client_ = rclcpp_action::create_client<NavigateThroughPoses>(this, action_name_);

    // 到达/出发守卫(分层安全优化 C3): 发车前查询前向通道状态,
    // 若仍处 STOP_FWD(障碍就在鼻尖)则先经 behavior_server 后退,避免把
    // 下一目标起点留在膨胀致命区("Starting point in lethal space")。
    backup_client_ = rclcpp_action::create_client<BackUp>(this, backup_action_);

    // 目标被占外推(2026-12-07 路线A,对标 ONS2 goal_relocate):订阅全局代价图栅格直接索引
    // 目标格代价(Humble nav2_msgs 无 GetCosts 服务,见
    // docs/offline/navigation2-humble/nav2_msgs/srv/;GetCostmap 全图传输开销大,故用话题缓存)。
    // 话题名默认 ROBOT_NS 感知(与 nav2 栈同命名空间),QoS 与 costmap 发布端对齐。
    auto costmap_cb = [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
      cached_global_costmap_ = msg;
      cached_global_costmap_mono_ = std::chrono::steady_clock::now();
    };
    const auto cm_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    global_costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic, cm_qos, costmap_cb);
    // Humble 部分栈发布 costmap 而非 costmap_raw;双订阅避免外推永久跳过
    if (costmap_topic.size() > 4 && costmap_topic.compare(costmap_topic.size() - 4, 4, "_raw") == 0) {
      const std::string costmap_topic_grid =
        costmap_topic.substr(0, costmap_topic.size() - 4);
      global_costmap_sub_alt_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        costmap_topic_grid, cm_qos, costmap_cb);
    }
    forward_zone_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      fz_topic_, rclcpp::QoS(1),
      [this](std_msgs::msg::UInt8::SharedPtr msg) {
        latest_fz_state_ = msg->data;
        latest_fz_mono_ = std::chrono::steady_clock::now();
      });
    safety_block_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      safety_block_topic_, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data && !latest_safety_blocked_) {
          latest_safety_blocked_since_ = std::chrono::steady_clock::now();
        } else if (!msg->data) {
          latest_safety_blocked_since_ = std::chrono::steady_clock::time_point{};
        }
        latest_safety_blocked_ = msg->data;
      });

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/d1_nav/localized_pose", rclcpp::QoS(5),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        cached_pose_ = msg;
        cached_pose_mono_ = std::chrono::steady_clock::now();
      });
    start_mono_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(this->get_logger(),
      "命名空间适配: fz_topic=%s backup_action=%s costmap_topic=%s%s",
      fz_topic_.c_str(), backup_action_.c_str(), costmap_topic.c_str(),
      global_costmap_sub_alt_ ? " (+costmap)" : "");
    RCLCPP_INFO(this->get_logger(),
      "安全闭锁重规划: topic=%s blocked=%.1fs cooldown=%.1fs max_replans=%d",
      safety_block_topic_.c_str(), safety_replan_block_sec_,
      safety_replan_cooldown_sec_, safety_replan_max_attempts_);

    RCLCPP_INFO(this->get_logger(),
      "巡检启动: waypoints_file=%s action=%s frame_id=%s poses=%zu loop=%d return_home=%d "
      "skip_loc_gate=%d resume=%d",
      waypoints_file_.c_str(), action_name_.c_str(), frame_id_.c_str(),
      all_poses_.size(), loop_ ? 1 : 0, return_home_ ? 1 : 0,
      skip_localization_gate_ ? 1 : 0, resume_from_pose_ ? 1 : 0);
  }

  int run() {
    if (!wait_for_server(std::chrono::seconds(120))) {
      RCLCPP_ERROR(this->get_logger(),
        "NavigateThroughPoses 不可用（超时 120s）: action=%s；检查 Nav2 是否激活、ROBOT_NS 与 action 前缀",
        action_name_.c_str());
      return 1;
    }
    if (!ensure_localization_ready()) return 3;
    if (!resume_from_pose_) {
      clear_progress();
      route_start_index_ = 0;
    }
    if (!wait_for_global_costmap()) {
      RCLCPP_WARN(this->get_logger(),
        "全局代价图未在限定时间内就绪,仍继续巡检(目标外推可能跳过)");
    }

    const double pause = scalar_d("waypoint_pause_duration_sec", 0.0);
    bool resume_applied = false;
    while (rclcpp::ok()) {
      std::vector<Waypoint> poses = build_poses();
      if (resume_from_pose_ && !resume_applied) {
        poses = trim_poses_for_resume(poses);
        resume_applied = true;
        if (poses.empty()) return 5;
      }
      bool accepted = false;
      int8_t status = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
      std::tie(accepted, status) = execute_route(poses, pause);
      if (!accepted) return 2;
      if (!rclcpp::ok()) return 4;

      if (return_home_) {
        if (!wait_for_global_costmap()) {
          RCLCPP_WARN(this->get_logger(),
            "归位前全局代价图未就绪,仍执行归位(外推可能跳过)");
        }
        std::tie(accepted, status) = return_home_goal();
        if (!accepted) return 2;
        if (!rclcpp::ok()) return 4;
      }

      if (status != action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) {
        RCLCPP_WARN(this->get_logger(), "本轮巡检未成功: status=%s(%d)",
          goal_status_label(status).c_str(), status);
      } else {
        RCLCPP_INFO(this->get_logger(), "本轮巡检及归位完成");
      }

      if (!loop_) {
        return (status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) ? 0 : 4;
      }
      if (status != action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) {
        spin_sleep(5.0);
      }
      clear_progress();
      route_start_index_ = 0;
      RCLCPP_INFO(this->get_logger(), "loop=True，开始下一轮巡检");
    }
    return 4;
  }

private:
  std::string scalar(const std::string & key, const std::string & def) const {
    const auto it = scalars_.find(key);
    return it == scalars_.end() ? def : it->second;
  }
  double scalar_d(const std::string & key, double def) const {
    const auto it = scalars_.find(key);
    if (it == scalars_.end()) return def;
    try {
      return std::stod(it->second);
    } catch (const std::exception &) {
      return def;
    }
  }
  int scalar_i(const std::string & key, int def) const {
    const auto it = scalars_.find(key);
    if (it == scalars_.end()) return def;
    try {
      return std::stoi(it->second);
    } catch (const std::exception &) {
      return def;
    }
  }

  static std::string goal_status_label(int8_t s) {
    switch (s) {
      case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED: return "SUCCEEDED";
      case action_msgs::msg::GoalStatus::STATUS_CANCELED: return "CANCELED";
      case action_msgs::msg::GoalStatus::STATUS_ABORTED: return "ABORTED";
      case action_msgs::msg::GoalStatus::STATUS_ACCEPTED: return "ACCEPTED";
      case action_msgs::msg::GoalStatus::STATUS_EXECUTING: return "EXECUTING";
      case action_msgs::msg::GoalStatus::STATUS_CANCELING: return "CANCELING";
      default: return "UNKNOWN";
    }
  }

  static int8_t result_code_to_goal_status(rclcpp_action::ResultCode code) {
    switch (code) {
      case rclcpp_action::ResultCode::SUCCEEDED: return action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
      case rclcpp_action::ResultCode::CANCELED: return action_msgs::msg::GoalStatus::STATUS_CANCELED;
      case rclcpp_action::ResultCode::ABORTED: return action_msgs::msg::GoalStatus::STATUS_ABORTED;
      default: return action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
    }
  }

  bool wait_for_server(std::chrono::seconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (client_->action_server_is_ready()) return true;
      rclcpp::spin_some(this->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return client_->action_server_is_ready();
  }

  bool lookup_localized_pose(geometry_msgs::msg::PoseStamped & out) {
    const double max_age = std::max(0.0, scalar_d("localization_max_tf_age_sec", 1.0));
    const auto now_steady = std::chrono::steady_clock::now();
    if (cached_pose_) {
      const double wall_age = std::chrono::duration<double>(now_steady - cached_pose_mono_).count();
      const double stamp_age = (this->now() - cached_pose_->header.stamp).seconds();
      if (cached_pose_->header.frame_id == frame_id_ &&
          wall_age <= max_age && stamp_age <= max_age) {
        out = *cached_pose_;
        return true;
      }
      return false;
    }

    const double fallback_after = std::max(0.0, scalar_d("tf_fallback_after_sec", 10.0));
    if (!tf_buffer_) {
      if (std::chrono::duration<double>(now_steady - start_mono_).count() < fallback_after) {
        return false;
      }
      RCLCPP_INFO(this->get_logger(), "未收到 /d1_nav/localized_pose，回退直连 TF 监听");
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, shared_from_this(), false);
      return false;
    }

    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform(frame_id_, "base_link", tf2::TimePointZero);
    } catch (const std::exception &) {
      return false;
    }
    const double age = (this->now() - t.header.stamp).seconds();
    if (age > max_age) return false;
    out.header.frame_id = frame_id_;
    out.pose.position.x = t.transform.translation.x;
    out.pose.position.y = t.transform.translation.y;
    out.pose.position.z = t.transform.translation.z;
    out.pose.orientation = t.transform.rotation;
    return true;
  }

  std::string cmd_vel_topic() {
    const std::string nn = strip_slashes(std::getenv("ROBOT_NS"));
    return nn.empty() ? "/cmd_vel_nav" : "/" + nn + "/cmd_vel_nav";
  }

  bool wait_for_localization() {
    const double timeout = std::max(1.0, scalar_d("localization_timeout_sec", 300.0));
    const bool assist = parse_bool(scalar("reloc_assist_enable", "true"));
    const double assist_wait = std::max(0.0, scalar_d("reloc_assist_wait_sec", 60.0));
    const double spin_rate = scalar_d("reloc_assist_spin_rad_s", 0.25);
    const double spin_max = scalar_d("reloc_assist_max_sec", 90.0);

    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::duration<double>(timeout);
    auto stable_since = std::chrono::steady_clock::time_point{};
    bool has_last = false;
    geometry_msgs::msg::PoseStamped last_pose;
    auto next_log = std::chrono::steady_clock::time_point{};
    bool assist_triggered = false;
    bool spinning = false;
    auto spin_start = std::chrono::steady_clock::now();
    auto spin_last_pub = std::chrono::steady_clock::now();
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr spin_pub;

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(this->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const auto now = std::chrono::steady_clock::now();
      geometry_msgs::msg::PoseStamped pose;
      const bool has_pose = lookup_localized_pose(pose);

      if (!has_pose) {
        stable_since = {};
        has_last = false;
      } else if (!has_last || planar_distance(pose, last_pose) > 0.30) {
        last_pose = pose;
        has_last = true;
        stable_since = now;
      } else if (std::chrono::duration<double>(now - stable_since).count() >= 3.0) {
        if (spinning) stop_spin(spin_pub);
        home_pose_ = pose;
        has_home_ = true;
        RCLCPP_INFO(this->get_logger(),
          "定位已就绪，记录本次出发点: x=%.3f y=%.3f yaw=%.3f",
          pose.pose.position.x, pose.pose.position.y,
          quaternion_to_yaw(pose.pose.orientation.x, pose.pose.orientation.y,
                            pose.pose.orientation.z, pose.pose.orientation.w));
        save_home_file();
        return true;
      }

      if (assist && !assist_triggered && !has_pose &&
          std::chrono::duration<double>(now - start).count() >= assist_wait) {
        assist_triggered = true;
        spinning = true;
        spin_start = now;
        RCLCPP_INFO(this->get_logger(),
          "重定位 %.0fs 未就绪，启动辅助旋转(原地慢速 %.2frad/s，最多 %.0fs)",
          assist_wait, spin_rate, spin_max);
      }
      if (spinning) {
        if (!spin_pub) spin_pub = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic(), 10);
        if (has_pose || std::chrono::duration<double>(now - spin_start).count() >= spin_max) {
          stop_spin(spin_pub);
          spinning = false;
          RCLCPP_INFO(this->get_logger(), "辅助旋转结束");
        } else if (std::chrono::duration<double>(now - spin_last_pub).count() >= 0.1) {
          geometry_msgs::msg::Twist m;
          m.angular.z = spin_rate;
          spin_pub->publish(m);
          spin_last_pub = now;
        }
      }
      if (now >= next_log) {
        RCLCPP_INFO(this->get_logger(), "等待重定位稳定（TF 新鲜且位置连续稳定 3s）…");
        next_log = now + std::chrono::seconds(5);
      }
    }
    if (spinning) stop_spin(spin_pub);
    RCLCPP_ERROR(this->get_logger(),
      "定位未在 %.0fs 内就绪，取消巡检；请检查 Odin map_mode=2、map->base_link TF 与重定位质量",
      timeout);
    return false;
  }

  bool ensure_localization_ready() {
    if (!skip_localization_gate_) return wait_for_localization();
    const double max_wait = std::max(0.1, scalar_d("resume_pose_max_wait_sec", 3.0));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(max_wait);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(this->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      geometry_msgs::msg::PoseStamped pose;
      if (lookup_localized_pose(pose)) {
        if (!load_home_from_disk()) {
          home_pose_ = pose;
          has_home_ = true;
          RCLCPP_WARN(this->get_logger(), "续巡：未找到 home 文件，归位将使用当前位姿");
        }
        RCLCPP_INFO(this->get_logger(), "续巡：跳过定位门禁，当前 x=%.3f y=%.3f",
          pose.pose.position.x, pose.pose.position.y);
        return true;
      }
    }
    RCLCPP_ERROR(this->get_logger(),
      "续巡：位姿不新鲜（/d1_nav/localized_pose 或 TF）；请先停栈重定位或遥控摆正");
    return false;
  }

  std::string map_stem() {
    return sanitize_stem(std::getenv("MAP_STEM") ? std::getenv("MAP_STEM") : "site01");
  }

  bool load_home_from_disk() {
    const std::string path = "/home/robot/maps/home_" + map_stem() + ".yaml";
    const auto m = parse_scalar_yaml(path);
    if (!m.count("x") || !m.count("y")) return false;
    double hx = 0.0, hy = 0.0, yaw = 0.0;
    try {
      hx = std::stod(m.at("x"));
      hy = std::stod(m.at("y"));
      if (m.count("yaw")) yaw = std::stod(m.at("yaw"));
    } catch (const std::exception &) {
      return false;
    }
    home_pose_.header.frame_id = frame_id_;
    home_pose_.pose.position.x = hx;
    home_pose_.pose.position.y = hy;
    home_pose_.pose.position.z = 0.0;
    double qx, qy, qz, qw;
    yaw_to_quaternion(yaw, qx, qy, qz, qw);
    home_pose_.pose.orientation.x = qx;
    home_pose_.pose.orientation.y = qy;
    home_pose_.pose.orientation.z = qz;
    home_pose_.pose.orientation.w = qw;
    has_home_ = true;
    RCLCPP_INFO(this->get_logger(), "续巡：已加载出发点 %s", path.c_str());
    return true;
  }

  static std::string compute_waypoints_signature(const std::vector<Waypoint> & wps) {
    uint64_t h = 14695981039346656037ULL;
    auto mix = [&h](uint64_t v) {
      for (int i = 0; i < 8; ++i) {
        h ^= (v & 0xffU);
        h *= 1099511628211ULL;
        v >>= 8;
      }
    };
    mix(static_cast<uint64_t>(wps.size()));
    for (const auto & w : wps) {
      mix(static_cast<uint64_t>(std::llround(w.x * 1000.0)));
      mix(static_cast<uint64_t>(std::llround(w.y * 1000.0)));
      mix(static_cast<uint64_t>(std::llround(w.yaw * 1000.0)));
    }
    std::ostringstream oss;
    oss << std::hex << std::setw(16) << std::setfill('0') << h;
    return oss.str();
  }

  void clear_progress() {
    std::error_code ec;
    std::filesystem::remove(progress_path_, ec);
  }

  void save_progress(int last_completed_index) {
    const std::string tmp = progress_path_ + ".tmp";
    {
      std::ofstream f(tmp, std::ios::trunc);
      if (!f.is_open()) return;
      f << "last_completed_index: " << last_completed_index << "\n";
      f << "waypoints_sig: " << route_sig_ << "\n";
      f << "updated_at: " << std::fixed << wall_time_sec() << "\n";
    }
    std::error_code ec;
    std::filesystem::rename(tmp, progress_path_, ec);
  }

  int progress_resume_start_index() {
    const auto m = parse_scalar_yaml(progress_path_);
    if (!m.count("last_completed_index")) return -1;
    if (m.count("waypoints_sig") && m.at("waypoints_sig") != route_sig_) {
      RCLCPP_WARN(this->get_logger(), "续巡：航点文件已变更，忽略旧进度索引并改用当前位姿几何匹配");
      return -1;
    }
    try {
      return std::stoi(m.at("last_completed_index")) + 1;
    } catch (const std::exception &) {
      return -1;
    }
  }

  std::vector<Waypoint> trim_poses_for_resume(const std::vector<Waypoint> & poses) {
    const int total = static_cast<int>(poses.size());
    const int start = progress_resume_start_index();
    if (start >= 0) {
      if (start >= total) {
        RCLCPP_ERROR(this->get_logger(), "续巡：进度显示 %d/%d 已完成，请用归位或重新开始", total, total);
        return {};
      }
      route_start_index_ = start;
      RCLCPP_INFO(this->get_logger(), "续巡：从进度航点 %d/%d 开始，剩余 %d 个",
        start + 1, total, total - start);
      return std::vector<Waypoint>(poses.begin() + start, poses.end());
    }
    const double radius = std::max(0.0, scalar_d("resume_waypoint_radius_m", 0.6));
    geometry_msgs::msg::PoseStamped pose;
    if (!lookup_localized_pose(pose)) {
      RCLCPP_ERROR(this->get_logger(), "续巡：无法读取当前位姿");
      return {};
    }
    const auto pr = trim_poses_by_position(poses, pose.pose.position.x, pose.pose.position.y, radius);
    if (pr.second.empty()) {
      RCLCPP_ERROR(this->get_logger(), "续巡：无进度且几何判断无需续点，请用归位或重新开始");
      return {};
    }
    route_start_index_ = pr.first - 1;
    RCLCPP_INFO(this->get_logger(), "续巡：几何兜底从航点 %d/%d 开始，剩余 %d 个",
      pr.first, total, static_cast<int>(pr.second.size()));
    return pr.second;
  }

  void stop_spin(rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub) {
    if (!pub) return;
    geometry_msgs::msg::Twist zero;
    for (int i = 0; i < 3; ++i) pub->publish(zero);
  }

  void save_home_file() {
    if (!has_home_) return;
    const std::string stem = map_stem();
    const char * mb = std::getenv("MAP_BIN");
    const std::string bin_name = mb ? mb : (stem + ".bin");
    const std::string bin_path = "/home/robot/maps/odin1/" + bin_name;
    long bin_size = -1;
    double bin_mtime = 0.0;
    struct stat st;
    if (::stat(bin_path.c_str(), &st) == 0) {
      bin_size = static_cast<long>(st.st_size);
      bin_mtime = static_cast<double>(st.st_mtime);
    }
    std::error_code ec;
    const std::string path = "/home/robot/maps/home_" + stem + ".yaml";
    const std::string tmp = path + ".tmp";
    {
      std::ofstream f(tmp, std::ios::trunc);
      if (!f.is_open()) return;
      f << std::fixed << std::setprecision(4)
        << "x: " << home_pose_.pose.position.x << "\n"
        << "y: " << home_pose_.pose.position.y << "\n"
        << "yaw: " << quaternion_to_yaw(home_pose_.pose.orientation.x, home_pose_.pose.orientation.y,
                                        home_pose_.pose.orientation.z, home_pose_.pose.orientation.w) << "\n"
        << "bin_path: " << bin_path << "\n"
        << "bin_size: " << bin_size << "\n"
        << "bin_mtime: " << bin_mtime << "\n"
        << "recorded_at: " << wall_time_sec() << "\n";
    }
    std::filesystem::rename(tmp, path, ec);
    if (!ec) RCLCPP_INFO(this->get_logger(), "出发点已持久化: %s", path.c_str());
  }

  std::vector<Waypoint> build_poses() {
    std::vector<Waypoint> deduped;
    for (const auto & wp : all_poses_) {
      if (!deduped.empty() && waypoint_distance(deduped.back(), wp) < 0.10) continue;
      deduped.push_back(wp);
    }
    if (return_home_ && has_home_ && !deduped.empty()) {
      Waypoint h{home_pose_.pose.position.x, home_pose_.pose.position.y,
                 quaternion_to_yaw(home_pose_.pose.orientation.x, home_pose_.pose.orientation.y,
                                   home_pose_.pose.orientation.z, home_pose_.pose.orientation.w)};
      if (waypoint_distance(deduped.back(), h) <= 0.20) deduped.pop_back();
    }
    if (deduped.empty()) {
      throw std::runtime_error("除归位点外没有有效航点");
    }
    return deduped;
  }

  void spin_sleep(double sec) {
    if (sec <= 0.0) return;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(this->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  NavigateThroughPoses::Goal make_goal(const std::vector<Waypoint> & wps) {
    NavigateThroughPoses::Goal goal;
    for (const auto & w : wps) {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = frame_id_;
      p.header.stamp = this->now();
      p.pose.position.x = w.x;
      p.pose.position.y = w.y;
      p.pose.position.z = 0.0;
      double qx, qy, qz, qw;
      yaw_to_quaternion(w.yaw, qx, qy, qz, qw);
      p.pose.orientation.x = qx;
      p.pose.orientation.y = qy;
      p.pose.orientation.z = qz;
      p.pose.orientation.w = qw;
      goal.poses.push_back(p);
    }
    return goal;
  }

  // 到达/出发守卫(分层安全优化 C3):
  // 发车前若前向通道仍处 STOP_FWD(纸箱/墙就在鼻尖),先经 behavior_server 后退 0.20m,
  // 避免"贴着障碍宣告到达/出发"并把下一目标起点留在 lethal space。
  // 2026-12-05 复审 P2-1: 后退后复核前向状态,仍 STOP 则最多重试 3 次;
  // 最终仍被阻挡时记录告警并按原目标执行(速度闸门仍是最后一道防线)。
  void arrival_guard() {
    const auto zone_fresh_stop = [this]() {
      const bool fresh =
        latest_fz_mono_.time_since_epoch().count() > 0 &&
        std::chrono::steady_clock::now() - latest_fz_mono_ < std::chrono::seconds(1);
      return fresh && latest_fz_state_ >= 4;
    };
    if (!zone_fresh_stop()) {
      return;  // 无数据或前向通道非 STOP: 不干预
    }
    RCLCPP_WARN(this->get_logger(),
      "到达/出发守卫: forward_zone=STOP_FWD,先后退 0.20m 再发目标");
    if (!backup_client_->wait_for_action_server(std::chrono::seconds(3))) {
      RCLCPP_WARN(this->get_logger(), "backup action 服务不可用,跳过守卫(按原目标执行)");
      return;
    }
    BackUp::Goal goal;
    goal.target.x = 0.20;  // Humble back_up 插件内部取负 -> 后退 0.2m
    goal.target.y = 0.0;
    goal.target.z = 0.0;
    goal.speed = 0.12;  // 2026-12-07: 0.05 低于底盘速度死区(双轮足实测 10s 零位移);0.12 待上狗阶梯标定回填
    goal.time_allowance.sec = 8;
    for (int attempt = 1; attempt <= 3; ++attempt) {
      auto gh_future = backup_client_->async_send_goal(goal);
      if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), gh_future,
          std::chrono::seconds(3)) != rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_WARN(this->get_logger(), "backup 目标未响应(第 %d/3 次)", attempt);
      } else {
        auto gh = gh_future.get();
        if (gh) {
          auto res_future = backup_client_->async_get_result(gh);
          rclcpp::spin_until_future_complete(this->get_node_base_interface(), res_future,
            std::chrono::seconds(12));
          if (res_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            backup_client_->async_cancel_goal(gh);
            RCLCPP_WARN(this->get_logger(), "后退守卫超时取消(第 %d/3 次)", attempt);
          } else {
            const auto res = res_future.get();
            RCLCPP_INFO(this->get_logger(), "后退守卫执行完成(第 %d/3 次, code=%d)",
              attempt, static_cast<int>(res.code));
          }
        }
      }
      // 复核: 退开 0.2m 后前向通道应解除 STOP;仍未解除则重试
      rclcpp::spin_some(this->get_node_base_interface());
      spin_sleep(0.5);
      if (!zone_fresh_stop()) {
        return;
      }
      RCLCPP_WARN(this->get_logger(), "后退后前向仍 STOP_FWD,重试守卫(第 %d/3 次后)", attempt);
    }
    RCLCPP_ERROR(this->get_logger(),
      "到达/出发守卫 3 次后退后前向仍 STOP_FWD: 按原目标执行(sdk 闸门兜底),请人工关注");
  }

  // 首发/归位前等待 global_costmap 至少一帧(Transient Local),目标外推与 lethal 检查才可靠。
  bool wait_for_global_costmap()
  {
    const double wait_sec = std::max(0.0, scalar_d("global_costmap_wait_sec", 60.0));
    if (wait_sec <= 0.0) {
      return query_goal_cost_ready();
    }
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(wait_sec);
    RCLCPP_INFO(this->get_logger(),
      "等待全局代价图(最多 %.0fs)，用于目标被占外推…", wait_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(this->get_node_base_interface());
      if (query_goal_cost_ready()) {
        RCLCPP_INFO(this->get_logger(), "全局代价图已就绪");
        return true;
      }
      spin_sleep(0.2);
    }
    return query_goal_cost_ready();
  }

  bool query_goal_cost_ready() const
  {
    return cached_global_costmap_ &&
      std::chrono::steady_clock::now() - cached_global_costmap_mono_ <=
        std::chrono::seconds(2);
  }

  // ---- 目标被占外推(2026-12-07 路线A,对标 ONS2 goal_relocate) ----
  bool query_goal_cost(const geometry_msgs::msg::PoseStamped & p, unsigned char & cost)
  {
    if (!query_goal_cost_ready()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "全局代价图数据不可用(未收到/超2s),跳过目标被占外推(按原目标执行)");
      return false;
    }
    const auto & g = *cached_global_costmap_;
    if (g.info.resolution <= 0.0 || g.info.width == 0 || g.info.height == 0) {
      return false;
    }
    const int gx = static_cast<int>(std::floor(
      (p.pose.position.x - g.info.origin.position.x) / g.info.resolution));
    const int gy = static_cast<int>(std::floor(
      (p.pose.position.y - g.info.origin.position.y) / g.info.resolution));
    if (gx < 0 || gy < 0 || gx >= static_cast<int>(g.info.width) ||
        gy >= static_cast<int>(g.info.height)) {
      return false;  // 目标在代价图窗口外:不干预
    }
    cost = g.data[static_cast<size_t>(gy) * g.info.width + gx];
    return true;
  }

  // 目标落在膨胀/致命区时,沿"来向->目标"向来向侧逐段回退,取首个代价低于阈值的点;
  // 255(NO_INFORMATION) 视为可通过(与规划器 allow_unknown 一致)。返回 false 表示外推失败,
  // 调用方跳过该航点(不再顶着箱子走 / 触发 Starting point in lethal space)。
  bool relocate_waypoint(Waypoint & w, const Waypoint & approach)
  {
    if (!goal_relocate_enable_) {
      return true;
    }
    const unsigned char threshold = static_cast<unsigned char>(
      std::max(1, std::min(253, scalar_i("goal_relocate_cost_threshold", 98))));
    const double step = std::max(0.05, scalar_d("goal_relocate_step_m", 0.15));
    const double max_back = std::max(step, scalar_d("goal_relocate_max_m", 1.0));

    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = frame_id_;
    p.header.stamp = this->now();
    p.pose.position.x = w.x;
    p.pose.position.y = w.y;
    p.pose.position.z = 0.0;
    p.pose.orientation.w = 1.0;

    unsigned char cost = 0;
    if (!query_goal_cost(p, cost) || cost < threshold || cost == 255) {
      return true;
    }

    const double dx = w.x - approach.x;
    const double dy = w.y - approach.y;
    const double len = std::hypot(dx, dy);
    if (len < 1e-3) {
      RCLCPP_WARN(this->get_logger(),
        "目标 (%.2f, %.2f) 被占(cost=%u)且与来向重合,无法外推,按原目标执行",
        w.x, w.y, static_cast<unsigned>(cost));
      return true;
    }
    const double ux = -dx / len;  // 外推方向:来向侧
    const double uy = -dy / len;
    const double ox = w.x, oy = w.y;
    for (double d = step; d <= max_back + 1e-6; d += step) {
      p.pose.position.x = ox + ux * d;
      p.pose.position.y = oy + uy * d;
      unsigned char c2 = 0;
      if (!query_goal_cost(p, c2)) {
        break;
      }
      if (c2 < threshold || c2 == 255) {
        w.x = p.pose.position.x;
        w.y = p.pose.position.y;
        RCLCPP_WARN(this->get_logger(),
          "目标 (%.2f, %.2f) 被占(cost=%u),向来向侧外推 %.2fm 至 (%.2f, %.2f)",
          ox, oy, static_cast<unsigned>(cost), d, w.x, w.y);
        return true;
      }
    }
    RCLCPP_ERROR(this->get_logger(),
      "目标 (%.2f, %.2f) 被占(cost=%u),外推 %.2fm 内无安全点,跳过该航点",
      ox, oy, static_cast<unsigned>(cost), max_back);
    return false;
  }

  // 整条航路的目标保护外推:首个航点来向=当前位姿,后续航点来向=原始前序航点(避免误差累积)。
  std::vector<Waypoint> relocate_route(const std::vector<Waypoint> & poses)
  {
    std::vector<Waypoint> out;
    out.reserve(poses.size());
    geometry_msgs::msg::PoseStamped cur;
    Waypoint approach{0.0, 0.0, 0.0};
    bool have_approach = lookup_localized_pose(cur);
    if (have_approach) {
      approach.x = cur.pose.position.x;
      approach.y = cur.pose.position.y;
    }
    for (size_t i = 0; i < poses.size(); ++i) {
      Waypoint w = poses[i];
      if (!have_approach) {
        out.push_back(w);
        approach = poses[i];
        have_approach = true;
        continue;
      }
      if (relocate_waypoint(w, approach)) {
        out.push_back(w);
      }
      approach = poses[i];
    }
    if (out.empty() && !poses.empty()) {
      RCLCPP_ERROR(this->get_logger(), "全部航点被占且外推失败,按原航路执行");
      return poses;
    }
    return out;
  }

  std::pair<bool, int8_t> execute_goal(const NavigateThroughPoses::Goal & goal) {
    const int retries = std::max(1, scalar_i("goal_retries", 20));
    const double retry_delay = scalar_d("goal_retry_delay_sec", 5.0);
    const double response_timeout = scalar_d("goal_response_timeout_sec", 10.0);
    const int loss_limit = std::max(1, scalar_i("localization_loss_cancel_sec", 5));
    NavigateThroughPoses::Goal remaining_goal = goal;
    int safety_replans = 0;
    bool apply_replan_cooldown = false;
    auto safety_replan_allowed_after = std::chrono::steady_clock::time_point::min();

    while (rclcpp::ok()) {
      if (remaining_goal.poses.empty()) {
        return {true, action_msgs::msg::GoalStatus::STATUS_SUCCEEDED};
      }
      GoalHandleNTP::SharedPtr goal_handle;
      std::shared_ptr<NavigationFeedbackProgress> feedback_progress;
      for (int attempt = 1; attempt <= retries; ++attempt) {
        if (!rclcpp::ok()) {
          return {true, action_msgs::msg::GoalStatus::STATUS_CANCELED};
        }
        NavigateThroughPoses::Goal attempt_goal = remaining_goal;
        const auto attempt_stamp = this->now();
        for (auto & pose : attempt_goal.poses) {
          pose.header.stamp = attempt_stamp;
        }
        const std::size_t attempt_pose_count = attempt_goal.poses.size();
        feedback_progress = std::make_shared<NavigationFeedbackProgress>();
        feedback_progress->poses_remaining.store(attempt_pose_count);

        rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions send_options;
        send_options.feedback_callback =
          [feedback_progress, attempt_pose_count](
          GoalHandleNTP::SharedPtr,
          const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback) {
            if (!feedback) {
              return;
            }
            const std::int64_t reported_remaining =
              static_cast<std::int64_t>(feedback->number_of_poses_remaining);
            if (reported_remaining <= 0 ||
                static_cast<std::uint64_t>(reported_remaining) > attempt_pose_count) {
              return;
            }

            const std::size_t reported_count =
              static_cast<std::size_t>(reported_remaining);
            std::size_t observed_count =
              feedback_progress->poses_remaining.load(std::memory_order_relaxed);
            while (reported_count < observed_count &&
                   !feedback_progress->poses_remaining.compare_exchange_weak(
                     observed_count, reported_count, std::memory_order_relaxed))
            {
            }
            feedback_progress->received.store(true, std::memory_order_release);
          };
        auto send_future = client_->async_send_goal(attempt_goal, send_options);
        const auto send_rc = rclcpp::spin_until_future_complete(
          this->get_node_base_interface(), send_future,
          std::chrono::duration<double>(response_timeout));
        if (send_rc == rclcpp::FutureReturnCode::SUCCESS) {
          goal_handle = send_future.get();
          if (goal_handle) break;
          RCLCPP_WARN(this->get_logger(), "目标被拒绝（第 %d/%d 次），%.0fs 后重试",
            attempt, retries, retry_delay);
        } else {
          RCLCPP_WARN(this->get_logger(), "目标应答超时（服务端未回包，DDS 异常）（第 %d/%d 次），%.0fs 后重试",
            attempt, retries, retry_delay);
        }
        spin_sleep(retry_delay);
        if (!rclcpp::ok()) break;
      }
      if (!goal_handle) {
        RCLCPP_ERROR(this->get_logger(), "目标未能被接受（已重试 %d 次）", retries);
        return {false, action_msgs::msg::GoalStatus::STATUS_UNKNOWN};
      }

      if (apply_replan_cooldown) {
        const auto cooldown = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(safety_replan_cooldown_sec_));
        safety_replan_allowed_after = std::chrono::steady_clock::now() + cooldown;
        apply_replan_cooldown = false;
      }

      int lost = 0;
      bool replan_requested = false;
      auto result_future = client_->async_get_result(goal_handle);
      while (rclcpp::ok()) {
        const auto result_rc = rclcpp::spin_until_future_complete(
          this->get_node_base_interface(), result_future, std::chrono::seconds(1));
        if (result_rc == rclcpp::FutureReturnCode::SUCCESS) break;

        const auto steady_now = std::chrono::steady_clock::now();
        double blocked_duration = 0.0;
        if (latest_safety_blocked_ &&
            latest_safety_blocked_since_ != std::chrono::steady_clock::time_point{}) {
          blocked_duration = std::chrono::duration_cast<std::chrono::duration<double>>(
            steady_now - latest_safety_blocked_since_).count();
        }
        const bool safety_block_persistent = latest_safety_blocked_ &&
          latest_safety_blocked_since_ != std::chrono::steady_clock::time_point{} &&
          steady_now >= safety_replan_allowed_after &&
          blocked_duration >= safety_replan_block_sec_;
        if (safety_block_persistent) {
          const bool retry_replan = safety_replans < safety_replan_max_attempts_;
          if (retry_replan) {
            RCLCPP_WARN(this->get_logger(),
              "正向命令被 SDK 安全层连续拦截 %.1fs，取消当前目标并重新规划（%d/%d）",
              blocked_duration, safety_replans + 1, safety_replan_max_attempts_);
          } else {
            RCLCPP_ERROR(this->get_logger(),
              "正向命令持续被 SDK 安全层拦截，已达 %d 次重新规划上限；停止本轮巡航",
              safety_replans);
          }

          try {
            auto cancel_future = client_->async_cancel_goal(goal_handle);
            rclcpp::spin_until_future_complete(
              this->get_node_base_interface(), cancel_future, std::chrono::seconds(3));
          } catch (const std::exception & e) {
            RCLCPP_ERROR(this->get_logger(),
              "安全重规划时取消 action 异常（%s）；停止发送新目标", e.what());
            return {false, action_msgs::msg::GoalStatus::STATUS_UNKNOWN};
          }
          if (result_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            rclcpp::spin_until_future_complete(
              this->get_node_base_interface(), result_future, std::chrono::seconds(5));
          }
          if (result_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            RCLCPP_ERROR(this->get_logger(),
              "安全重规划时无法确认旧导航 action 已结束；不发送并发目标，停止本轮巡航");
            return {false, action_msgs::msg::GoalStatus::STATUS_UNKNOWN};
          }

          const auto wrapped = result_future.get();
          if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
            return {true, action_msgs::msg::GoalStatus::STATUS_SUCCEEDED};
          }
          if (!retry_replan) {
            return {false, result_code_to_goal_status(wrapped.code)};
          }

          const std::size_t attempted_pose_count = remaining_goal.poses.size();
          const bool got_progress_feedback = feedback_progress &&
            feedback_progress->received.load(std::memory_order_acquire);
          if (attempted_pose_count > 1 && !got_progress_feedback) {
            RCLCPP_ERROR(this->get_logger(),
              "多航点安全重规划未收到有效 NavigateThroughPoses 进度反馈；"
              "停止巡航，避免重发已完成航点");
            return {false, action_msgs::msg::GoalStatus::STATUS_UNKNOWN};
          }

          const std::size_t reported_remaining = feedback_progress ?
            feedback_progress->poses_remaining.load(std::memory_order_acquire) :
            attempted_pose_count;
          if (reported_remaining > attempted_pose_count) {
            RCLCPP_ERROR(this->get_logger(),
              "安全重规划进度反馈超出本次目标航点数；停止巡航");
            return {false, action_msgs::msg::GoalStatus::STATUS_UNKNOWN};
          }
          const std::size_t completed_prefix = attempted_pose_count - reported_remaining;
          remaining_goal.poses.erase(
            remaining_goal.poses.begin(),
            remaining_goal.poses.begin() + static_cast<std::ptrdiff_t>(completed_prefix));
          RCLCPP_INFO(this->get_logger(),
            "安全重规划航点进度: 已完成前缀=%zu 剩余=%zu",
            completed_prefix, remaining_goal.poses.size());
          if (remaining_goal.poses.empty()) {
            return {true, action_msgs::msg::GoalStatus::STATUS_SUCCEEDED};
          }

          ++safety_replans;
          apply_replan_cooldown = true;
          replan_requested = true;
          break;
        }

        geometry_msgs::msg::PoseStamped tmp;
        if (!lookup_localized_pose(tmp)) {
          ++lost;
          if (lost >= loss_limit) {
            RCLCPP_ERROR(this->get_logger(), "定位连续丢失 %ds，取消当前目标避免失控", lost);
            client_->async_cancel_goal(goal_handle);
            rclcpp::spin_until_future_complete(
              this->get_node_base_interface(), result_future, std::chrono::seconds(5));
            return {true, action_msgs::msg::GoalStatus::STATUS_CANCELED};
          }
        } else {
          lost = 0;
        }
      }

      if (replan_requested) continue;
      if (!rclcpp::ok() ||
          result_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        try {
          client_->async_cancel_goal(goal_handle);
        } catch (const std::exception &) {
        }
        return {true, action_msgs::msg::GoalStatus::STATUS_CANCELED};
      }
      const auto wrapped = result_future.get();
      return {true, result_code_to_goal_status(wrapped.code)};
    }
    return {true, action_msgs::msg::GoalStatus::STATUS_CANCELED};
  }

  std::pair<bool, int8_t> execute_route(const std::vector<Waypoint> & poses, double pause) {
    // 目标被占外推(2026-12-07 路线A):派发前对整条航路做目标保护外推。
    // 注意:被跳过的航点会使进度索引与原始航路错位,续巡几何兜底可容忍(索引近似)。
    const auto rel_poses = relocate_route(poses);
    if (pause <= 0.0) {
      arrival_guard();
      const auto r = execute_goal(make_goal(rel_poses));
      if (r.first && r.second == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED &&
          !rel_poses.empty()) {
        save_progress(static_cast<int>(poses.size()) - 1 + route_start_index_);
      }
      return r;
    }
    int8_t status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
    for (size_t i = 0; i < rel_poses.size(); ++i) {
      arrival_guard();
      const auto r = execute_goal(make_goal(std::vector<Waypoint>{rel_poses[i]}));
      if (!r.first) return {false, action_msgs::msg::GoalStatus::STATUS_UNKNOWN};
      status = r.second;
      if (status != action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) {
        RCLCPP_WARN(this->get_logger(), "航点 %d/%d 未完成，中断后续航点",
          static_cast<int>(i + 1), static_cast<int>(rel_poses.size()));
        break;
      }
      save_progress(static_cast<int>(i) + route_start_index_);
      const int wp_idx = static_cast<int>(i + 1);
      const int wp_total = static_cast<int>(rel_poses.size());
      if (i + 1 < rel_poses.size()) {
        RCLCPP_INFO(this->get_logger(), "航点 %d/%d 完成，停 %.1fs", wp_idx, wp_total, pause);
        spin_sleep(pause);
        if (!rclcpp::ok()) break;
      } else {
        RCLCPP_INFO(this->get_logger(), "航点 %d/%d 完成（末航点）", wp_idx, wp_total);
      }
    }
    return {true, status};
  }

  std::pair<bool, int8_t> return_home_goal() {
    const int home_retries = std::max(1, scalar_i("home_retries", 3));
    int8_t status = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
    for (int attempt = 1; attempt <= home_retries; ++attempt) {
      if (!rclcpp::ok()) break;
      RCLCPP_INFO(this->get_logger(), "下发返回出发点目标（第 %d/%d 次）", attempt, home_retries);
      arrival_guard();
      Waypoint h{home_pose_.pose.position.x, home_pose_.pose.position.y,
                 quaternion_to_yaw(home_pose_.pose.orientation.x, home_pose_.pose.orientation.y,
                                   home_pose_.pose.orientation.z, home_pose_.pose.orientation.w)};
      // 归位点被占外推(2026-12-07 路线A):向来向(当前位置)侧回退;外推失败本轮跳过。
      geometry_msgs::msg::PoseStamped cur;
      if (lookup_localized_pose(cur)) {
        const Waypoint approach{cur.pose.position.x, cur.pose.position.y, 0.0};
        if (!relocate_waypoint(h, approach)) {
          RCLCPP_ERROR(this->get_logger(), "归位点被占且外推失败,本轮归位跳过,3s 后重试");
          spin_sleep(3.0);
          if (!rclcpp::ok()) break;
          continue;
        }
      }
      const auto r = execute_goal(make_goal(std::vector<Waypoint>{h}));
      if (!r.first) return {false, action_msgs::msg::GoalStatus::STATUS_UNKNOWN};
      status = r.second;
      if (!rclcpp::ok() || status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) break;
      if (attempt < home_retries) {
        RCLCPP_WARN(this->get_logger(), "归位中断，3s 后自动继续归位");
        spin_sleep(3.0);
        if (!rclcpp::ok()) break;
      }
    }
    return {true, status};
  }

  std::string waypoints_file_;
  std::string action_name_;
  std::string frame_id_;
  std::string fz_topic_;
  std::string safety_block_topic_;
  std::string backup_action_;
  bool loop_ = false;
  bool return_home_ = true;
  bool skip_localization_gate_ = false;
  bool resume_from_pose_ = false;
  std::string progress_path_;
  std::string route_sig_;
  int route_start_index_ = 0;

  std::map<std::string, std::string> scalars_;
  std::vector<Waypoint> all_poses_;

  rclcpp_action::Client<NavigateThroughPoses>::SharedPtr client_;
  rclcpp_action::Client<BackUp>::SharedPtr backup_client_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr global_costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr global_costmap_sub_alt_;
  nav_msgs::msg::OccupancyGrid::SharedPtr cached_global_costmap_;
  std::chrono::steady_clock::time_point cached_global_costmap_mono_;
  bool goal_relocate_enable_ = true;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr forward_zone_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr safety_block_sub_;
  uint8_t latest_fz_state_ = 0;
  std::chrono::steady_clock::time_point latest_fz_mono_;
  bool latest_safety_blocked_ = false;
  std::chrono::steady_clock::time_point latest_safety_blocked_since_{};
  double safety_replan_block_sec_ = 2.0;
  double safety_replan_cooldown_sec_ = 4.0;
  int safety_replan_max_attempts_ = 3;
  geometry_msgs::msg::PoseStamped::SharedPtr cached_pose_;
  std::chrono::steady_clock::time_point cached_pose_mono_;
  std::chrono::steady_clock::time_point start_mono_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  geometry_msgs::msg::PoseStamped home_pose_;
  bool has_home_ = false;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  int code = 1;
  try {
    auto node = std::make_shared<PatrolNavigate>();
    code = node->run();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("patrol_navigate"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
