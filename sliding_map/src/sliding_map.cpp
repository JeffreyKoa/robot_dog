// sliding_map: D1 路线A 自研节点(行为对齐 ONS2 sliding_map 规格,非源码移植)。
//
// 功能:
//  - 订阅 2D 扫描(/scan,来自 pointcloud_to_laserscan 的 cloud_raw 投影)+ 里程计;
//  - 维护 odom 系滑窗占用栅格:每格只存"最近命中 tick",占用由年龄惰性判定(衰减记忆);
//  - 视野内有限射线:沿程(盲区半径外)清障、命中格标记;无回波(+inf)射线与 FOV 外方位
//    完全不清障——障碍转出 Odin 120° FOV 后按 cell_decay_sec 保留数秒,解决盲区鬼影问题;
//  - 每帧对栅格做 360° 射线合成,输出 /scan_360(inf 段=空旷,配合 obstacle_layer inf_is_valid)
//    与调试栅格 /odin1/sliding_map。
//
// 近身盲区语义(与 ONS2 一致):blind_radius 内既不清障也不标记,旧命中自然衰减;
// 合成扫描输出下限钳制到 blind_radius,贴身障碍会以盲区半径外推的形式进入代价图。

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

class SlidingMap : public rclcpp::Node
{
public:
  SlidingMap() : Node("sliding_map")
  {
    this->declare_parameter<std::string>("scan_topic", "scan");
    this->declare_parameter<std::string>("odom_topic", "odin1/odometry_highfreq");
    this->declare_parameter<std::string>("scan360_topic", "odin1/scan_360");
    this->declare_parameter<std::string>("grid_topic", "odin1/sliding_map");
    this->declare_parameter<double>("resolution", 0.05);
    this->declare_parameter<double>("map_width_m", 40.0);
    this->declare_parameter<double>("map_height_m", 40.0);
    this->declare_parameter<double>("cell_decay_sec", 7.0);
    this->declare_parameter<double>("max_range", 12.0);
    this->declare_parameter<double>("blind_radius", 0.35);
    this->declare_parameter<int>("rays_360", 720);
    this->declare_parameter<double>("grid_publish_hz", 2.0);

    this->get_parameter("scan_topic", scan_topic_);
    this->get_parameter("odom_topic", odom_topic_);
    this->get_parameter("scan360_topic", scan360_topic_);
    this->get_parameter("grid_topic", grid_topic_);
    this->get_parameter("resolution", res_);
    this->get_parameter("map_width_m", map_width_m_);
    this->get_parameter("map_height_m", map_height_m_);
    this->get_parameter("cell_decay_sec", cell_decay_sec_);
    this->get_parameter("max_range", max_range_);
    this->get_parameter("blind_radius", blind_radius_);
    this->get_parameter("rays_360", rays_360_);
    this->get_parameter("grid_publish_hz", grid_publish_hz_);

    res_ = std::clamp(res_, 0.02, 0.2);
    blind_radius_ = std::max(0.1, blind_radius_);
    max_range_ = std::max(1.0, max_range_);
    rays_360_ = std::max(36, rays_360_);
    W_ = std::max(1, static_cast<int>(std::lround(map_width_m_ / res_)));
    H_ = std::max(1, static_cast<int>(std::lround(map_height_m_ / res_)));
    if (static_cast<size_t>(W_) * static_cast<size_t>(H_) > 4'000'000) {
      RCLCPP_WARN(this->get_logger(), "grid too large (%dx%d), 保持上限 2000x2000",
                  W_, H_);
      W_ = std::min(W_, 2000);
      H_ = std::min(H_, 2000);
    }
    // 初始按 10Hz 扫描估计衰减 tick 数,首帧后由 EMA 实测帧间隔修正。
    decay_ticks_ = std::max(
      static_cast<uint16_t>(1), static_cast<uint16_t>(std::lround(cell_decay_sec_ * 10.0)));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&SlidingMap::scanCallback, this, std::placeholders::_1));
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&SlidingMap::odomCallback, this, std::placeholders::_1));
    scan360_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(scan360_topic_, 10);
    grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      grid_topic_, rclcpp::QoS(1).transient_local());
    if (grid_publish_hz_ > 0.0) {
      grid_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / grid_publish_hz_),
        std::bind(&SlidingMap::publishGrid, this));
    }

    RCLCPP_INFO(this->get_logger(),
      "sliding_map start: scan=%s odom=%s -> scan360=%s grid=%s "
      "res=%.3f win=%dx%d decay=%.1fs max_range=%.1f blind=%.2f rays=%d",
      scan_topic_.c_str(), odom_topic_.c_str(), scan360_topic_.c_str(), grid_topic_.c_str(),
      res_, W_, H_, cell_decay_sec_, max_range_, blind_radius_, rays_360_);
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    px_ = msg->pose.pose.position.x;
    py_ = msg->pose.pose.position.y;
    const auto & q = msg->pose.pose.orientation;
    const double siny = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    yaw_ = std::atan2(siny, cosy);
    has_odom_ = true;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (!has_odom_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "尚未收到里程计 %s,跳过本帧(scan360 不发布)", odom_topic_.c_str());
      return;
    }

    const rclcpp::Time now = this->now();
    if (last_scan_time_.nanoseconds() != 0) {
      const double dt = (now - last_scan_time_).seconds();
      if (dt > 0.0 && dt < 2.0) {
        ema_dt_ = (ema_dt_ <= 0.0) ? dt : 0.9 * ema_dt_ + 0.1 * dt;
        decay_ticks_ = std::max(
          static_cast<uint16_t>(1),
          static_cast<uint16_t>(std::lround(cell_decay_sec_ / ema_dt_)));
      }
    }
    last_scan_time_ = now;
    ++tick_;  // uint16 回绕;差值比较对 <32767 tick 的间隔安全(衰减最多数百 tick)

    ensureGrid(px_, py_);

    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double r = msg->ranges[i];
      // 无回波(+inf)或到达量程上限的射线:完全不清障,保留近身盲区与既有记忆。
      // range_max 段按"无回波"处理,防止上游把空扇区填成 range_max 时打出 12m 假墙。
      if (!std::isfinite(r) || r >= msg->range_max - 1e-3) {
        continue;
      }
      if (r < blind_radius_) {
        continue;  // 近身盲区:不标记不清障
      }
      const double a = msg->angle_min + static_cast<double>(i) * msg->angle_increment + yaw_;
      insertRay(a, r);
    }

    publishScan360(msg->header.stamp);
  }

  // ---- 栅格 ----
  int cellX(double x) const { return static_cast<int>(std::floor((x - ox_) / res_)); }
  int cellY(double y) const { return static_cast<int>(std::floor((y - oy_) / res_)); }
  bool inBounds(int gx, int gy) const
  {
    return gx >= 0 && gx < W_ && gy >= 0 && gy < H_;
  }

  void ensureGrid(double px, double py)
  {
    if (!grid_ready_) {
      ox_ = std::floor((px - W_ * res_ / 2.0) / res_) * res_;
      oy_ = std::floor((py - H_ * res_ / 2.0) / res_) * res_;
      cells_.assign(static_cast<size_t>(W_) * static_cast<size_t>(H_), 0);
      grid_ready_ = true;
      return;
    }
    // 机器人接近窗口边缘(默认 5m)时整体平移半窗,保持机器人在窗口中心附近
    const double margin = 5.0;
    if (px - ox_ < margin || (ox_ + W_ * res_) - px < margin ||
        py - oy_ < margin || (oy_ + H_ * res_) - py < margin)
    {
      shiftGrid(px, py);
    }
  }

  void shiftGrid(double px, double py)
  {
    const double nx = std::floor((px - W_ * res_ / 2.0) / res_) * res_;
    const double ny = std::floor((py - H_ * res_ / 2.0) / res_) * res_;
    if (nx == ox_ && ny == oy_) {
      return;
    }
    const int gx0 = static_cast<int>(std::lround((nx - ox_) / res_));
    const int gy0 = static_cast<int>(std::lround((ny - oy_) / res_));
    std::vector<uint16_t> nc(static_cast<size_t>(W_) * static_cast<size_t>(H_), 0);
    const int xlo = std::max(0, -gx0), xhi = std::min(W_, W_ - gx0);
    const int ylo = std::max(0, -gy0), yhi = std::min(H_, H_ - gy0);
    for (int y = ylo; y < yhi; ++y) {
      for (int x = xlo; x < xhi; ++x) {
        nc[static_cast<size_t>(y) * W_ + x] =
          cells_[static_cast<size_t>(y + gy0) * W_ + (x + gx0)];
      }
    }
    cells_.swap(nc);
    ox_ = nx;
    oy_ = ny;
  }

  // Amanatides-Woo 栅格步进:从 (x0,y0) 沿单位向量 (dx,dy) 访问沿途栅格,
  // cb(gx,gy,t_entry) 返回 false 停止;t_max 为步进上限。
  void raycastCells(
    double x0, double y0, double dx, double dy, double t_max,
    const std::function<bool(int, int, double)> & cb)
  {
    int gx = cellX(x0);
    int gy = cellY(y0);
    if (!inBounds(gx, gy)) {
      return;
    }
    const int step_x = (dx >= 0.0) ? 1 : -1;
    const int step_y = (dy >= 0.0) ? 1 : -1;
    const double tdx = (dx != 0.0) ? std::abs(1.0 / dx) : std::numeric_limits<double>::infinity();
    const double tdy = (dy != 0.0) ? std::abs(1.0 / dy) : std::numeric_limits<double>::infinity();
    double tmx = std::numeric_limits<double>::infinity();
    double tmy = std::numeric_limits<double>::infinity();
    if (dx != 0.0) {
      const double bx = step_x > 0 ? ox_ + (gx + 1) * res_ : ox_ + gx * res_;
      tmx = (bx - x0) / dx;
    }
    if (dy != 0.0) {
      const double by = step_y > 0 ? oy_ + (gy + 1) * res_ : oy_ + gy * res_;
      tmy = (by - y0) / dy;
    }
    double t = 0.0;
    while (t <= t_max) {
      if (!cb(gx, gy, t)) {
        return;
      }
      if (tmx < tmy) {
        t = tmx;
        tmx += tdx;
        gx += step_x;
      } else {
        t = tmy;
        tmy += tdy;
        gy += step_y;
      }
      if (!inBounds(gx, gy)) {
        return;
      }
    }
  }

  void insertRay(double a, double r)
  {
    const double dx = std::cos(a);
    const double dy = std::sin(a);
    const int hx = cellX(px_ + dx * r);
    const int hy = cellY(py_ + dy * r);
    raycastCells(px_, py_, dx, dy, r, [&](int gx, int gy, double t) {
      if (t < blind_radius_) {
        return true;  // 近身盲区不碰
      }
      if (gx == hx && gy == hy) {
        return false;  // 命中格在射线终点,停止(不沿程清除)
      }
      cells_[static_cast<size_t>(gy) * W_ + gx] = 0;  // 沿程清障
      return true;
    });
    if (inBounds(hx, hy)) {
      cells_[static_cast<size_t>(hy) * W_ + hx] = tick_;
    }
  }

  bool occupied(int gx, int gy) const
  {
    const uint16_t age = static_cast<uint16_t>(
      tick_ - cells_[static_cast<size_t>(gy) * W_ + gx]);
    return age <= decay_ticks_;
  }

  void publishScan360(const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::LaserScan out;
    out.header.stamp = stamp;
    out.header.frame_id = "base_link";
    out.angle_min = -M_PI;
    out.angle_max = M_PI;
    out.angle_increment = 2.0 * M_PI / static_cast<double>(rays_360_);
    out.range_min = static_cast<float>(blind_radius_);
    out.range_max = static_cast<float>(max_range_);
    out.ranges.resize(static_cast<size_t>(rays_360_));

    for (int i = 0; i < rays_360_; ++i) {
      const double a = -M_PI + static_cast<double>(i) * out.angle_increment + yaw_;
      const double dx = std::cos(a);
      const double dy = std::sin(a);
      double r = std::numeric_limits<double>::infinity();
      raycastCells(px_, py_, dx, dy, max_range_, [&](int gx, int gy, double t) {
        if (occupied(gx, gy)) {
          r = t;
          return false;
        }
        return true;
      });
      if (std::isfinite(r) && r < blind_radius_) {
        r = blind_radius_;  // 近身障碍按盲区半径外推标记(保守)
      }
      out.ranges[static_cast<size_t>(i)] = static_cast<float>(r);
    }
    scan360_pub_->publish(out);
  }

  void publishGrid()
  {
    if (!grid_ready_ || grid_pub_->get_subscription_count() == 0) {
      return;
    }
    nav_msgs::msg::OccupancyGrid g;
    const rclcpp::Time now = this->now();
    g.header.stamp = now;
    g.header.frame_id = "odom";
    g.info.map_load_time = now;
    g.info.resolution = static_cast<float>(res_);
    g.info.width = static_cast<uint32_t>(W_);
    g.info.height = static_cast<uint32_t>(H_);
    g.info.origin.position.x = ox_;
    g.info.origin.position.y = oy_;
    g.info.origin.position.z = 0.0;
    g.info.origin.orientation.w = 1.0;
    g.data.resize(static_cast<size_t>(W_) * static_cast<size_t>(H_));
    for (int y = 0; y < H_; ++y) {
      for (int x = 0; x < W_; ++x) {
        g.data[static_cast<size_t>(y) * W_ + x] = occupied(x, y) ? 100 : 0;
      }
    }
    grid_pub_->publish(g);
  }

  // ---- 接口与状态 ----
  std::string scan_topic_;
  std::string odom_topic_;
  std::string scan360_topic_;
  std::string grid_topic_;
  double res_ = 0.05;
  double map_width_m_ = 40.0;
  double map_height_m_ = 40.0;
  double cell_decay_sec_ = 7.0;
  double max_range_ = 12.0;
  double blind_radius_ = 0.35;
  int rays_360_ = 720;
  double grid_publish_hz_ = 2.0;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan360_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::TimerBase::SharedPtr grid_timer_;

  bool has_odom_ = false;
  double px_ = 0.0, py_ = 0.0, yaw_ = 0.0;
  rclcpp::Time last_scan_time_;
  double ema_dt_ = 0.0;
  uint16_t decay_ticks_ = 70;
  uint16_t tick_ = 0;

  bool grid_ready_ = false;
  int W_ = 0, H_ = 0;
  double ox_ = 0.0, oy_ = 0.0;
  std::vector<uint16_t> cells_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SlidingMap>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
