#include "wait_zone_scan_filter/wait_zone_scan_filter.hpp"

#include <cmath>
#include <limits>
#include <utility>

#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer_interface.h>

namespace wait_zone_scan_filter
{

WaitZoneScanFilter::WaitZoneScanFilter(const rclcpp::NodeOptions & options)
: Node("wait_zone_scan_filter", options)
{
  const auto low_topic = declare_parameter<std::string>("low_scan_topic", "/low_scan");
  const auto high_topic = declare_parameter<std::string>("high_scan_topic", "/high_scan");
  const auto mask_topic = declare_parameter<std::string>("mask_topic", "/binary_filter_mask");
  const auto avoid_topic = declare_parameter<std::string>("avoid_scan_topic", "/avoid_scan");
  const auto stop_topic = declare_parameter<std::string>("stop_scan_topic", "/stop_scan");
  const auto state_topic = declare_parameter<std::string>("binary_state_topic", "/binary_state");
  global_frame_ = declare_parameter<std::string>("global_frame", "map");
  robot_frame_ = declare_parameter<std::string>("robot_frame", "base_link");
  mask_threshold_ = declare_parameter<double>("mask_threshold", 50.0);          // BinaryFilter の flip_threshold と同じ意味
  match_radius_ = declare_parameter<double>("match_radius", 0.35);              // 胴 (high_scan) と足 (low_scan) のずれ + 時刻のずれ
  high_scan_timeout_ = declare_parameter<double>("high_scan_timeout", 0.3);     // low_scan と時刻がこれ以上離れた stop_scan は使わない
  escape_detect_time_ = declare_parameter<double>("escape_detect_time", 0.5);   // 範囲の中で binary_state が false のまま、この時間で escape とみなす

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

  const auto reliable = rclcpp::QoS(10).reliable();
  avoid_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(avoid_topic, reliable);
  stop_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(stop_topic, reliable);
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  mask_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    mask_topic, latched, std::bind(&WaitZoneScanFilter::onMask, this, std::placeholders::_1));
  state_sub_ = create_subscription<std_msgs::msg::Bool>(
    state_topic, latched, std::bind(&WaitZoneScanFilter::onState, this, std::placeholders::_1));
  high_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    high_topic, rclcpp::SensorDataQoS(), std::bind(&WaitZoneScanFilter::onHigh, this, std::placeholders::_1));
  low_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    low_topic, rclcpp::SensorDataQoS(), std::bind(&WaitZoneScanFilter::onLow, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(), "%s + %s + %s -> %s (stop), %s (avoid)", low_topic.c_str(), high_topic.c_str(),
    mask_topic.c_str(), stop_topic.c_str(), avoid_topic.c_str());
}

// ------------------------------------------------------------------ 入力
void WaitZoneScanFilter::onMask(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  const auto & info = msg->info;
  mask_width_ = info.width;
  mask_height_ = info.height;
  mask_origin_x_ = info.origin.position.x;
  mask_origin_y_ = info.origin.position.y;
  mask_resolution_ = info.resolution;
  mask_.assign(msg->data.size(), 0);
  size_t cells = 0;
  for (size_t i = 0; i < msg->data.size(); ++i) {
    if (static_cast<double>(msg->data[i]) > mask_threshold_) {
      mask_[i] = 1;
      ++cells;
    }
  }
  has_mask_ = true;
  RCLCPP_INFO(get_logger(), "wait zone mask: %u x %u, %zu cells in zone", mask_width_, mask_height_, cells);
}

void WaitZoneScanFilter::onState(const std_msgs::msg::Bool::ConstSharedPtr msg)
{
  binary_state_ = msg->data;
}

bool WaitZoneScanFilter::inZone(double x, double y) const
{
  const auto ix = static_cast<int64_t>(std::floor((x - mask_origin_x_) / mask_resolution_));
  const auto iy = static_cast<int64_t>(std::floor((y - mask_origin_y_) / mask_resolution_));
  if (ix < 0 || ix >= static_cast<int64_t>(mask_width_) || iy < 0 || iy >= static_cast<int64_t>(mask_height_)) {
    return false;
  }
  return mask_[static_cast<size_t>(iy) * mask_width_ + static_cast<size_t>(ix)] != 0;
}

void WaitZoneScanFilter::updateEscape()
{
  // BinaryFilter の escape 中か (ロボットは範囲の中なのに binary_state が false のまま) を更新する
  bool robot_in_zone = false;
  try {
    const auto t = tf_buffer_->lookupTransform(global_frame_, robot_frame_, tf2::TimePointZero);
    robot_in_zone = inZone(t.transform.translation.x, t.transform.translation.y);
  } catch (const tf2::TransformException &) {
  }
  const auto now = get_clock()->now();
  if (robot_in_zone && !binary_state_) {
    if (!mismatch_since_) {
      mismatch_since_ = now;
    }
  } else {
    mismatch_since_.reset();
  }
  bool escaping;
  if (!robot_in_zone) {
    escaping = false;   // 範囲を出たら元に戻す
  } else if (escaping_) {
    escaping = true;    // 範囲の中にいる間は通し続ける
  } else {
    escaping = mismatch_since_ && (now - *mismatch_since_).seconds() >= escape_detect_time_;
  }
  if (escaping != escaping_) {
    RCLCPP_INFO(
      get_logger(), "escape %s: %s", escaping ? "started" : "finished",
      escaping ? "not filtering (avoid_scan = low_scan, stop_scan empty)" : "filtering again");
    escaping_ = escaping;
  }
}

std::optional<WaitZoneScanFilter::ScanPoints> WaitZoneScanFilter::scanPoints(const sensor_msgs::msg::LaserScan & scan)
{
  // 有効なビームの番号と、global_frame での x, y を返す (TF が取れなければ空)
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_buffer_->lookupTransform(global_frame_, scan.header.frame_id, tf2_ros::fromMsg(scan.header.stamp));
  } catch (const tf2::TransformException &) {
    try {   // 時刻の TF がまだ無いときは最新で代用する
      t = tf_buffer_->lookupTransform(global_frame_, scan.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "no transform %s -> %s: %s", scan.header.frame_id.c_str(),
        global_frame_.c_str(), e.what());
      return std::nullopt;
    }
  }
  const auto & q = t.transform.rotation;
  const tf2::Matrix3x3 rot(tf2::Quaternion(q.x, q.y, q.z, q.w));   // 上下逆さのセンサーもあるので 3 次元で回す
  const double tx = t.transform.translation.x;
  const double ty = t.transform.translation.y;
  ScanPoints pts;
  pts.index.reserve(scan.ranges.size());
  pts.point.reserve(scan.ranges.size());
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
      continue;
    }
    const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double lx = r * std::cos(a);
    const double ly = r * std::sin(a);
    pts.index.push_back(i);
    pts.point.push_back({rot[0][0] * lx + rot[0][1] * ly + tx, rot[1][0] * lx + rot[1][1] * ly + ty});
  }
  return pts;
}

// ------------------------------------------------------------------ 出力
void WaitZoneScanFilter::onHigh(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  sensor_msgs::msg::LaserScan out;
  out.header = msg->header;
  out.angle_min = msg->angle_min;
  out.angle_max = msg->angle_max;
  out.angle_increment = msg->angle_increment;
  out.time_increment = msg->time_increment;
  out.scan_time = msg->scan_time;
  out.range_min = msg->range_min;
  out.range_max = msg->range_max;
  out.ranges.assign(msg->ranges.size(), std::numeric_limits<float>::infinity());
  out.intensities.assign(msg->intensities.size(), 0.0f);
  zone_points_.clear();
  zone_stamp_ = rclcpp::Time(msg->header.stamp);
  has_zone_stamp_ = true;
  if (has_mask_) {
    updateEscape();
  }
  if (has_mask_ && !escaping_) {
    if (const auto pts = scanPoints(*msg)) {
      for (size_t k = 0; k < pts->index.size(); ++k) {
        const auto & p = pts->point[k];
        if (!inZone(p.x, p.y)) {
          continue;
        }
        const size_t i = pts->index[k];
        out.ranges[i] = msg->ranges[i];
        if (i < out.intensities.size()) {
          out.intensities[i] = msg->intensities[i];
        }
        zone_points_.push_back(p);
      }
    }
  }
  stop_pub_->publish(out);
}

void WaitZoneScanFilter::onLow(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  if (zone_points_.empty() || !has_zone_stamp_ ||
    std::abs((rclcpp::Time(msg->header.stamp) - zone_stamp_).seconds()) > high_scan_timeout_)
  {
    avoid_pub_->publish(*msg);
    return;
  }
  const auto pts = scanPoints(*msg);
  if (!pts) {
    avoid_pub_->publish(*msg);
    return;
  }
  const double r2 = match_radius_ * match_radius_;
  sensor_msgs::msg::LaserScan out = *msg;
  for (size_t k = 0; k < pts->index.size(); ++k) {
    const auto & p = pts->point[k];
    for (const auto & z : zone_points_) {
      const double dx = p.x - z.x;
      const double dy = p.y - z.y;
      if (dx * dx + dy * dy <= r2) {
        // inf: コストマップでは「奥まで何もない」(inf_is_valid) として消す
        out.ranges[pts->index[k]] = std::numeric_limits<float>::infinity();
        break;
      }
    }
  }
  avoid_pub_->publish(out);
}

}  // namespace wait_zone_scan_filter

RCLCPP_COMPONENTS_REGISTER_NODE(wait_zone_scan_filter::WaitZoneScanFilter)
