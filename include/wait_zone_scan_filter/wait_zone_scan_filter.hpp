#ifndef WAIT_ZONE_SCAN_FILTER__WAIT_ZONE_SCAN_FILTER_HPP_
#define WAIT_ZONE_SCAN_FILTER__WAIT_ZONE_SCAN_FILTER_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace wait_zone_scan_filter
{

// 待機範囲 (BinaryFilter のマスク) の中の背の高い物を、「避ける物」から「止まる物」に分ける。
//   stop_scan  = high_scan のうち、点が待機範囲の中にあるビームだけ (ほかは inf)。PolygonStop が見る
//   avoid_scan = low_scan から、stop_scan の点の match_radius 以内の点を inf にしたもの。obstacle_layer が見る
// マスクを受け取っていないときは avoid_scan = low_scan、stop_scan は全て inf。
// 範囲の判定はロボットの位置ではなく点の位置で行う。
// BinaryFilter の escape 中 (ロボットが範囲の中にいるのに binary_state が escape_detect_time 以上 false) は分けずに通し、
// ロボットがその範囲を出るまで通し続ける (戻すと物がまたコストマップから消え、経路が物を通って再び止まるため)。
class WaitZoneScanFilter : public rclcpp::Node
{
public:
  explicit WaitZoneScanFilter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct Point
  {
    double x;
    double y;
  };
  struct ScanPoints
  {
    std::vector<size_t> index;   // 有効なビームの番号
    std::vector<Point> point;    // global_frame での位置
  };

  void onMask(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void onState(const std_msgs::msg::Bool::ConstSharedPtr msg);
  void onHigh(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void onLow(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);

  void updateEscape();
  std::optional<ScanPoints> scanPoints(const sensor_msgs::msg::LaserScan & scan);
  bool inZone(double x, double y) const;

  // parameters
  std::string global_frame_;
  std::string robot_frame_;
  double mask_threshold_;
  double match_radius_;
  double high_scan_timeout_;
  double escape_detect_time_;

  // state
  std::vector<uint8_t> mask_;   // 1: 待機範囲の中
  bool has_mask_{false};
  uint32_t mask_width_{0};
  uint32_t mask_height_{0};
  double mask_origin_x_{0.0};
  double mask_origin_y_{0.0};
  double mask_resolution_{1.0};
  std::vector<Point> zone_points_;   // 最新の stop_scan の点 (global_frame)
  rclcpp::Time zone_stamp_;
  bool has_zone_stamp_{false};
  bool binary_state_{false};
  std::optional<rclcpp::Time> mismatch_since_;   // ロボットが範囲の中なのに binary_state が false になった時刻
  bool escaping_{false};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr avoid_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr stop_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr mask_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr high_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr low_sub_;
};

}  // namespace wait_zone_scan_filter

#endif  // WAIT_ZONE_SCAN_FILTER__WAIT_ZONE_SCAN_FILTER_HPP_
