#include "cone_drive/cone_drive.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace cone_drive
{

namespace
{

double normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

ConeDriver::ConeDriver()
: Node("cone_driver"), last_scan_time_(this->now())
{
  max_range_ = std::max(0.3, this->declare_parameter("max_range", max_range_));
  cluster_dist_ = std::max(0.03, this->declare_parameter("cluster_dist", cluster_dist_));
  min_cluster_points_ = static_cast<size_t>(std::max<int64_t>(
    1, this->declare_parameter("min_cluster_points", static_cast<int64_t>(min_cluster_points_))));
  min_passable_width_ =
    std::max(0.10, this->declare_parameter("min_passable_width", min_passable_width_));
  gap_threshold_ = std::max(0.10, this->declare_parameter("gap_threshold", gap_threshold_));
  max_gap_width_ = std::max(gap_threshold_, this->declare_parameter("max_gap_width", max_gap_width_));
  fov_rad_ = this->declare_parameter("fov_rad", fov_rad_);
  angle_penalty_ = this->declare_parameter("angle_penalty", angle_penalty_);
  kp_angular_ = this->declare_parameter("kp_angular", kp_angular_);
  cruise_speed_ = std::max(0.0, this->declare_parameter("cruise_speed", cruise_speed_));
  front_stop_dist_ = std::max(0.0, this->declare_parameter("front_stop_dist", front_stop_dist_));
  front_slow_dist_ = std::max(
    front_stop_dist_ + 0.05, this->declare_parameter("front_slow_dist", front_slow_dist_));
  front_check_half_angle_ =
    std::max(0.05, this->declare_parameter("front_check_half_angle", front_check_half_angle_));
  turn_slowdown_gain_ =
    std::clamp(this->declare_parameter("turn_slowdown_gain", turn_slowdown_gain_), 0.0, 1.0);
  min_turn_linear_ratio_ =
    std::clamp(this->declare_parameter("min_turn_linear_ratio", min_turn_linear_ratio_), 0.0, 1.0);
  corner_clearance_rad_ =
    std::max(0.10, this->declare_parameter("corner_clearance_rad", corner_clearance_rad_));
  centering_range_ =
    std::max(0.20, this->declare_parameter("centering_range", centering_range_));
  k_center_ = std::max(0.0, this->declare_parameter("k_center", k_center_));
  max_center_bias_ = std::max(0.0, this->declare_parameter("max_center_bias", max_center_bias_));
  target_alpha_ = std::clamp(this->declare_parameter("target_alpha", target_alpha_), 0.1, 1.0);
  hysteresis_bonus_ = std::max(0.0, this->declare_parameter("hysteresis_bonus", hysteresis_bonus_));
  scan_timeout_sec_ = this->declare_parameter("scan_timeout_sec", scan_timeout_sec_);
  min_track_points_ = static_cast<size_t>(
    std::max<int64_t>(1, this->declare_parameter("min_track_points", static_cast<int64_t>(min_track_points_))));
  finish_empty_frames_ = static_cast<size_t>(
    std::max<int64_t>(1, this->declare_parameter("finish_empty_frames", static_cast<int64_t>(finish_empty_frames_))));
  max_linear_speed_ = std::max(0.0, this->declare_parameter("max_linear_speed", max_linear_speed_));
  max_angular_speed_ = std::max(0.0, this->declare_parameter("max_angular_speed", max_angular_speed_));
  linear_sign_ = this->declare_parameter("linear_sign", linear_sign_);
  angular_sign_ = this->declare_parameter("angular_sign", angular_sign_);
  lidar_yaw_offset_rad_ = this->declare_parameter("lidar_yaw_offset_rad", lidar_yaw_offset_rad_);

  auto qos = rclcpp::SensorDataQoS();
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", qos, std::bind(&ConeDriver::scanCallback, this, std::placeholders::_1));

  cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

  safety_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&ConeDriver::safetyTimerCallback, this));

  RCLCPP_INFO(
    this->get_logger(),
    "cone_driver started: front FOV +/-%.1f deg, max_range=%.2fm, min_width=%.2fm, cruise=%.2fm/s (linear_sign=%.1f, angular_sign=%.1f)",
    fov_rad_ * 180.0 / M_PI, max_range_, min_passable_width_, cruise_speed_,
    linear_sign_, angular_sign_);
}

void ConeDriver::safetyTimerCallback()
{
  if (finished_) {
    publishCommand(0.0, 0.0);
    return;
  }
  if (!has_scan_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for /scan...");
    publishCommand(0.0, 0.0);
    return;
  }
  const double elapsed = (this->now() - last_scan_time_).seconds();
  if (elapsed > scan_timeout_sec_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Scan timeout (%.2fs > %.2fs). Stopping.", elapsed, scan_timeout_sec_);
    publishCommand(0.0, 0.0);
  }
}

void ConeDriver::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  last_scan_time_ = this->now();
  has_scan_ = true;

  if (finished_) {
    publishCommand(0.0, 0.0);
    return;
  }

  const auto points = extractFrontPoints(msg);
  if (updateTrackState(points.size())) {
    RCLCPP_INFO(this->get_logger(), "Track finished. Stopping robot.");
    publishCommand(0.0, 0.0);
    return;
  }

  const auto cones = clusterCones(points);
  if (cones.empty()) {
    const double slow_speed = cruise_speed_ * 0.5;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 500,
      "No front cones within %.2fm -> linear=%.2f, angular=0.00",
      max_range_, slow_speed * linear_sign_);
    publishCommand(slow_speed, 0.0);
    return;
  }

  const double front_min_dist = computeFrontMinDistance(points);
  double best_perp_width = 0.0;
  double best_euc_gap = 0.0;
  const double raw_target = computeTargetAngle(cones, best_perp_width, best_euc_gap);
  const double center_bias = computeCenteringBias(points, raw_target);
  const double desired_target = std::clamp(raw_target + center_bias, -fov_rad_, fov_rad_);

  if (!has_filtered_target_) {
    filtered_target_angle_ = desired_target;
    has_filtered_target_ = true;
  } else {
    filtered_target_angle_ =
      target_alpha_ * desired_target + (1.0 - target_alpha_) * filtered_target_angle_;
  }
  const double target_angle = filtered_target_angle_;

  const double turn_ratio = std::clamp(std::fabs(target_angle) / fov_rad_, 0.0, 1.0);
  double linear_cmd =
    cruise_speed_ * std::max(min_turn_linear_ratio_, 1.0 - turn_slowdown_gain_ * turn_ratio);
  double angular_cmd = kp_angular_ * target_angle;

  if (front_min_dist <= front_stop_dist_) {
    linear_cmd = 0.0;
    if (std::fabs(angular_cmd) < 0.8) {
      angular_cmd = (target_angle >= 0.0) ? 0.8 : -0.8;
    }
  } else if (front_min_dist < front_slow_dist_) {
    const double dist_ratio =
      (front_min_dist - front_stop_dist_) / std::max(1e-3, front_slow_dist_ - front_stop_dist_);
    linear_cmd *= std::clamp(dist_ratio, 0.0, 1.0);
  }

  const double clamped_v =
    std::clamp(linear_cmd, 0.0, max_linear_speed_) * linear_sign_;
  const double clamped_w = std::clamp(
    angular_cmd * angular_sign_, -max_angular_speed_, max_angular_speed_);
  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 500,
    "Cones=%zu, gap=%.2fm, front_min=%.2fm, target=%.1f deg (bias=%+.1f) -> linear=%.2f, angular=%.2f",
    cones.size(), best_perp_width,
    std::isfinite(front_min_dist) ? front_min_dist : max_range_,
    target_angle * 180.0 / M_PI, center_bias * 180.0 / M_PI, clamped_v, clamped_w);
  publishCommand(linear_cmd, angular_cmd);
}

bool ConeDriver::updateTrackState(size_t valid_point_count)
{
  if (valid_point_count >= min_track_points_) {
    if (!has_entered_track_) {
      RCLCPP_INFO(this->get_logger(), "Entered cone track (%zu points).", valid_point_count);
    }
    has_entered_track_ = true;
    empty_scan_count_ = 0;
    return false;
  }

  if (has_entered_track_ && valid_point_count < 2) {
    ++empty_scan_count_;
    if (empty_scan_count_ >= finish_empty_frames_) {
      finished_ = true;
      return true;
    }
  } else {
    empty_scan_count_ = 0;
  }
  return false;
}

std::vector<ConeDriver::ScanPoint> ConeDriver::extractFrontPoints(
  const sensor_msgs::msg::LaserScan::SharedPtr msg) const
{
  std::vector<ScanPoint> points;

  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const float r = msg->ranges[i];
    if (
      !std::isfinite(r) || r <= 0.0f || r < msg->range_min || r > msg->range_max ||
      r > max_range_)
    {
      continue;
    }
    const double raw_angle =
      msg->angle_min + static_cast<double>(i) * msg->angle_increment;
    const double norm_angle = normalizeAngle(raw_angle + lidar_yaw_offset_rad_);
    if (std::fabs(norm_angle) <= fov_rad_) {
      const double dist = static_cast<double>(r);
      points.push_back(ScanPoint{norm_angle, dist, dist * std::cos(norm_angle), dist * std::sin(norm_angle)});
    }
  }

  // Sort from -fov_rad_ (front-right) to +fov_rad_ (front-left) across the 0/2pi wrap.
  std::sort(
    points.begin(), points.end(),
    [](const ScanPoint & a, const ScanPoint & b) {return a.angle < b.angle;});

  return points;
}

std::vector<ConeDriver::ConeCluster> ConeDriver::clusterCones(
  const std::vector<ScanPoint> & points) const
{
  std::vector<ConeCluster> all_clusters;
  for (const auto & pt : points) {
    if (all_clusters.empty()) {
      all_clusters.push_back(ConeCluster{pt, pt, 1});
      continue;
    }
    const auto & prev = all_clusters.back().left_edge;
    const double dist = std::hypot(pt.x - prev.x, pt.y - prev.y);
    if (dist <= cluster_dist_) {
      all_clusters.back().left_edge = pt;
      ++all_clusters.back().count;
    } else {
      all_clusters.push_back(ConeCluster{pt, pt, 1});
    }
  }

  std::vector<ConeCluster> filtered;
  for (const auto & c : all_clusters) {
    if (c.count >= min_cluster_points_) {
      filtered.push_back(c);
    }
  }
  return (filtered.size() >= 2) ? filtered : all_clusters;
}

double ConeDriver::computeFrontMinDistance(const std::vector<ScanPoint> & points) const
{
  double min_dist = std::numeric_limits<double>::infinity();
  for (const auto & pt : points) {
    if (std::fabs(pt.angle) <= front_check_half_angle_ && pt.range < min_dist) {
      min_dist = pt.range;
    }
  }
  return min_dist;
}

double ConeDriver::computeCenteringBias(
  const std::vector<ScanPoint> & points,
  double raw_target_angle) const
{
  // Taper centering correction during sharp turns so it never fights cornering.
  const double straight_weight =
    std::clamp(1.0 - std::fabs(raw_target_angle) / (0.85 * fov_rad_), 0.0, 1.0);
  if (straight_weight <= 0.0) {
    return 0.0;
  }

  double left_min = centering_range_;
  double right_min = centering_range_;
  bool has_left = false;
  bool has_right = false;

  for (const auto & pt : points) {
    if (pt.range > centering_range_) {
      continue;
    }
    if (pt.angle >= 0.25 && pt.angle <= 1.48) {
      has_left = true;
      left_min = std::min(left_min, pt.range);
    } else if (pt.angle <= -0.25 && pt.angle >= -1.48) {
      has_right = true;
      right_min = std::min(right_min, pt.range);
    }
  }

  if (!has_left && !has_right) {
    return 0.0;
  }

  // Steer gently away from the closer side toward the center of the corridor.
  const double raw_bias = k_center_ * (left_min - right_min) * straight_weight;
  return std::clamp(raw_bias, -max_center_bias_, max_center_bias_);
}

double ConeDriver::computeTargetAngle(
  const std::vector<ConeCluster> & cones,
  double & best_perp_width,
  double & best_euc_gap) const
{
  best_perp_width = 0.0;
  best_euc_gap = 0.0;
  if (cones.empty()) {
    return 0.0;
  }

  // Find the widest cone-to-cone gate in real time: the road/turn width is
  // wider than the spacing between adjacent cones along a blocking wall.
  bool found_gate = false;
  double best_score = -std::numeric_limits<double>::infinity();
  double best_angle = 0.0;

  for (size_t i = 0; i + 1 < cones.size(); ++i) {
    const auto & p1 = cones[i].left_edge;
    const auto & p2 = cones[i + 1].right_edge;

    const double mx = 0.5 * (p1.x + p2.x);
    const double my = 0.5 * (p1.y + p2.y);
    const double mid_angle = std::atan2(my, mx);

    const double dx = p2.x - p1.x;
    const double dy = p2.y - p1.y;
    const double euc_gap = std::hypot(dx, dy);
    const double perp_width =
      std::fabs(-dx * std::sin(mid_angle) + dy * std::cos(mid_angle));

    if (
      perp_width >= min_passable_width_ && euc_gap >= gap_threshold_ &&
      euc_gap <= max_gap_width_)
    {
      double score = perp_width - angle_penalty_ * std::fabs(mid_angle);
      if (has_filtered_target_ && std::fabs(mid_angle - filtered_target_angle_) <= 0.35) {
        score += hysteresis_bonus_;
      }
      if (score > best_score) {
        found_gate = true;
        best_score = score;
        best_angle = mid_angle;
        best_perp_width = perp_width;
        best_euc_gap = euc_gap;
      }
    }
  }

  if (found_gate) {
    return best_angle;
  }

  // Fallback when all detected cones are tightly packed on one side/front wall:
  // turn around the wider open side while hugging the corner cone.
  const double right_span = cones.front().right_edge.angle - (-fov_rad_);
  const double left_span = fov_rad_ - cones.back().left_edge.angle;
  if (left_span >= right_span) {
    return std::min(fov_rad_, cones.back().left_edge.angle + corner_clearance_rad_);
  }
  return std::max(-fov_rad_, cones.front().right_edge.angle - corner_clearance_rad_);
}

void ConeDriver::publishCommand(double linear_x, double angular_z)
{
  const double forward_speed = std::clamp(linear_x, 0.0, max_linear_speed_);
  const double signed_v = std::clamp(forward_speed * linear_sign_, -max_linear_speed_, max_linear_speed_);
  const double clamped_w = std::clamp(angular_z * angular_sign_, -max_angular_speed_, max_angular_speed_);

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = this->now();
  cmd.twist.linear.x = signed_v;
  cmd.twist.angular.z = clamped_w;
  cmd_pub_->publish(cmd);
}

}  // namespace cone_drive