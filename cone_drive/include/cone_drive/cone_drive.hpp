#pragma once

#include <cmath>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <utility>
#include <vector>

namespace cone_drive
{

class ConeDriver : public rclcpp::Node
{
public:
  ConeDriver();

private:
  struct ScanPoint
  {
    double angle;
    double range;
    double x;
    double y;
  };

  struct ConeCluster
  {
    ScanPoint right_edge;
    ScanPoint left_edge;
    size_t count;
  };

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void safetyTimerCallback();
  std::vector<ScanPoint> extractFrontPoints(
    const sensor_msgs::msg::LaserScan::SharedPtr msg) const;
  std::vector<ConeCluster> clusterCones(const std::vector<ScanPoint> & points) const;
  double computeFrontMinDistance(const std::vector<ScanPoint> & points) const;
  double computeCenteringBias(
    const std::vector<ScanPoint> & points,
    double raw_target_angle) const;
  double computeTargetAngle(
    const std::vector<ConeCluster> & cones,
    double & best_perp_width,
    double & best_euc_gap) const;
  bool updateTrackState(size_t valid_point_count);
  void publishCommand(double linear_x, double angular_z);

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr safety_timer_;

  rclcpp::Time last_scan_time_;
  bool has_scan_{false};
  bool has_entered_track_{false};
  bool finished_{false};
  bool has_filtered_target_{false};
  double filtered_target_angle_{0.0};
  size_t empty_scan_count_{0};

  double max_range_{0.85};
  double cluster_dist_{0.12};
  size_t min_cluster_points_{2};
  double min_passable_width_{0.24};
  double gap_threshold_{0.26};
  double max_gap_width_{1.60};
  double fov_rad_{M_PI / 2.0};
  double angle_penalty_{0.03};
  double kp_angular_{1.5};
  double cruise_speed_{0.10};
  double front_stop_dist_{0.22};
  double front_slow_dist_{0.40};
  double front_check_half_angle_{0.35};
  double turn_slowdown_gain_{0.85};
  double min_turn_linear_ratio_{0.15};
  double corner_clearance_rad_{0.50};
  double centering_range_{0.55};
  double k_center_{0.8};
  double max_center_bias_{0.25};
  double target_alpha_{0.45};
  double hysteresis_bonus_{0.04};
  double scan_timeout_sec_{0.4};
  size_t min_track_points_{6};
  size_t finish_empty_frames_{8};
  double max_linear_speed_{0.22};
  double max_angular_speed_{2.84};
  double linear_sign_{-1.0};
  double angular_sign_{1.0};
  double lidar_yaw_offset_rad_{0.0};
};

}  // namespace cone_drive