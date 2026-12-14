#pragma once

#include <cmath>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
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
    double cx;
    double cy;
    double center_angle;
    double center_range;
    double width;
    size_t count;
  };

  struct GateResult
  {
    bool found_road{false};
    double target_angle{0.0};
    double goal_x{0.50};
    double goal_y{0.0};
    double euc_gap{0.0};
    double perp_width{0.0};
  };

  struct DriveCommand
  {
    double linear_x{0.0};
    double angular_z{0.0};
    double min_clearance{0.0};
    bool is_pivot{false};
  };

  struct RememberedCone
  {
    ConeCluster cluster;
    rclcpp::Time last_seen;
  };

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void safetyTimerCallback();

  std::vector<ScanPoint> extractFrontPoints(
    const sensor_msgs::msg::LaserScan::SharedPtr msg) const;
  std::vector<ConeCluster> clusterCones(
    const std::vector<ScanPoint> & points,
    std::vector<ScanPoint> & cone_points_out) const;
  double computeFrontMinDistance(const std::vector<ScanPoint> & points) const;
  double computeFrontConeDistance(const std::vector<ConeCluster> & cones) const;
  GateResult findBestRoadGate(
    const std::vector<ConeCluster> & cones,
    double front_min_dist) const;
  DriveCommand selectSafeTrajectory(
    const std::vector<ScanPoint> & points,
    const std::vector<ConeCluster> & cones,
    const GateResult & gate) const;

  bool updateTrackState(
    size_t valid_point_count, size_t live_strict_cone_count, bool has_true_cone_road);
  void publishCommand(double linear_x, double angular_z);

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr safety_timer_;

  rclcpp::Time last_scan_time_;
  rclcpp::Time prev_scan_time_;
  rclcpp::Time zero_cone_start_time_;
  rclcpp::Time no_road_start_time_;
  rclcpp::Time extended_no_road_start_time_;
  rclcpp::Time exit_start_time_;
  bool has_scan_{false};
  bool has_entered_track_{false};
  bool zero_cone_timer_active_{false};
  bool no_road_timer_active_{false};
  bool extended_no_road_timer_active_{false};
  bool exiting_track_{false};
  bool finished_{false};
  bool has_filtered_target_{false};
  double filtered_target_angle_{0.0};
  std::vector<RememberedCone> remembered_cones_;
  double last_linear_cmd_{0.0};
  double last_angular_cmd_{0.0};
  double target_linear_cmd_{0.0};
  double target_angular_cmd_{0.0};
  double current_linear_cmd_{0.0};
  double current_angular_cmd_{0.0};
  int pivot_dir_{0};
  double pivot_accum_rad_{0.0};
  double turn_accum_rad_{0.0};
  size_t empty_scan_count_{0};

  // LiDAR front 180 deg & cone clustering parameters
  double fov_rad_{M_PI / 2.0};
  double max_range_{0.90};
  double cluster_dist_{0.08};
  size_t min_cluster_points_{2};
  double max_cone_width_{0.18};

  // Real 50cm road measures 0.57-0.635m center-to-center; 40cm walls are 0.50-0.55m; diagonals are >=0.66m.
  double target_road_width_{0.595};
  double road_min_width_{0.555};
  double road_max_width_{0.635};
  double fallback_min_width_{0.545};
  double fallback_max_width_{0.68};
  double min_passable_perp_{0.24};
  double min_gate_facing_ratio_{0.40};
  double angle_penalty_{0.25};
  double dist_penalty_{0.45};
  double hysteresis_bonus_{0.06};
  double corner_clearance_rad_{0.50};
  double cone_persist_sec_{0.45};

  // DWA autonomous trajectory rollout parameters
  double cruise_speed_{0.22};
  double max_linear_speed_{0.22};
  double max_angular_speed_{2.84};
  double max_angular_step_{0.65};
  double robot_half_length_{0.075};
  double robot_half_width_{0.075};
  double cone_base_radius_{0.095};
  double collision_radius_{0.17};
  double lidar_forward_offset_{0.025};
  double rear_body_offset_{0.075};
  double sim_time_{0.8};
  double sim_dt_{0.1};
  double weight_goal_{1.6};
  double weight_heading_{1.1};
  double weight_clearance_{2.4};
  double weight_speed_{0.60};
  double weight_smooth_{0.85};
  double weight_curve_{0.55};
  double front_stop_dist_{0.24};
  double front_slow_dist_{0.42};
  double front_check_half_angle_{0.38};
  double pivot_angular_speed_{2.10};
  double target_alpha_{0.50};
  double fast_target_alpha_{0.85};

  // Safety & hardware direction parameters
  double scan_timeout_sec_{0.8};
  double strict_cone_width_{0.16};
  double finish_zero_cone_sec_{0.25};
  double finish_no_road_sec_{0.55};
  double finish_extended_no_road_sec_{2.00};
  double exit_glide_sec_{0.0};
  double exit_glide_speed_{0.16};
  double exit_stop_obstacle_dist_{0.20};
  size_t min_track_points_{6};
  size_t finish_empty_frames_{8};
  double linear_sign_{-1.0};
  double angular_sign_{1.0};
  double lidar_yaw_offset_rad_{0.0};
};

}  // namespace cone_drive