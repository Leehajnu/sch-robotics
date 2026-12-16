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
: Node("cone_driver"),
  last_scan_time_(this->now()),
  prev_scan_time_(this->now()),
  zero_cone_start_time_(this->now()),
  no_road_start_time_(this->now()),
  extended_no_road_start_time_(this->now()),
  exit_start_time_(this->now())
{
  fov_rad_ = this->declare_parameter("fov_rad", fov_rad_);
  max_range_ = std::max(0.4, this->declare_parameter("max_range", max_range_));
  cluster_dist_ = std::max(0.03, this->declare_parameter("cluster_dist", cluster_dist_));
  min_cluster_points_ = static_cast<size_t>(std::max<int64_t>(
    1, this->declare_parameter("min_cluster_points", static_cast<int64_t>(min_cluster_points_))));
  max_cone_width_ = std::max(0.05, this->declare_parameter("max_cone_width", max_cone_width_));

  target_road_width_ =
    std::max(0.25, this->declare_parameter("target_road_width", target_road_width_));
  road_min_width_ = std::max(0.20, this->declare_parameter("road_min_width", road_min_width_));
  road_max_width_ =
    std::max(road_min_width_ + 0.05, this->declare_parameter("road_max_width", road_max_width_));
  fallback_min_width_ =
    std::max(0.15, this->declare_parameter("fallback_min_width", fallback_min_width_));
  fallback_max_width_ = std::max(
    fallback_min_width_ + 0.05,
    this->declare_parameter("fallback_max_width", fallback_max_width_));
  min_passable_perp_ =
    std::max(0.15, this->declare_parameter("min_passable_perp", min_passable_perp_));
  min_gate_facing_ratio_ = std::clamp(
    this->declare_parameter("min_gate_facing_ratio", min_gate_facing_ratio_), 0.0, 1.0);
  angle_penalty_ = this->declare_parameter("angle_penalty", angle_penalty_);
  dist_penalty_ = std::max(0.0, this->declare_parameter("dist_penalty", dist_penalty_));
  hysteresis_bonus_ = std::max(0.0, this->declare_parameter("hysteresis_bonus", hysteresis_bonus_));
  corner_clearance_rad_ =
    std::max(0.10, this->declare_parameter("corner_clearance_rad", corner_clearance_rad_));

  cruise_speed_ = std::max(0.0, this->declare_parameter("cruise_speed", cruise_speed_));
  max_linear_speed_ = std::max(0.0, this->declare_parameter("max_linear_speed", max_linear_speed_));
  max_angular_speed_ =
    std::max(0.1, this->declare_parameter("max_angular_speed", max_angular_speed_));
  max_angular_step_ = std::max(0.1, this->declare_parameter("max_angular_step", max_angular_step_));
  collision_radius_ =
    std::max(0.12, this->declare_parameter("collision_radius", collision_radius_));
  rear_body_offset_ =
    std::max(0.0, this->declare_parameter("rear_body_offset", rear_body_offset_));
  sim_time_ = std::max(0.3, this->declare_parameter("sim_time", sim_time_));
  sim_dt_ = std::max(0.05, this->declare_parameter("sim_dt", sim_dt_));
  weight_goal_ = std::max(0.0, this->declare_parameter("weight_goal", weight_goal_));
  weight_heading_ = std::max(0.0, this->declare_parameter("weight_heading", weight_heading_));
  weight_clearance_ = std::max(0.0, this->declare_parameter("weight_clearance", weight_clearance_));
  weight_speed_ = std::max(0.0, this->declare_parameter("weight_speed", weight_speed_));
  weight_smooth_ = std::max(0.0, this->declare_parameter("weight_smooth", weight_smooth_));
  weight_curve_ = std::max(0.0, this->declare_parameter("weight_curve", weight_curve_));
  pivot_angular_speed_ =
    std::max(0.2, this->declare_parameter("pivot_angular_speed", pivot_angular_speed_));
  front_stop_dist_ = std::max(0.0, this->declare_parameter("front_stop_dist", front_stop_dist_));
  front_slow_dist_ = std::max(
    front_stop_dist_ + 0.05, this->declare_parameter("front_slow_dist", front_slow_dist_));
  front_check_half_angle_ =
    std::max(0.05, this->declare_parameter("front_check_half_angle", front_check_half_angle_));
  target_alpha_ = std::clamp(this->declare_parameter("target_alpha", target_alpha_), 0.1, 1.0);
  fast_target_alpha_ =
    std::clamp(this->declare_parameter("fast_target_alpha", fast_target_alpha_), target_alpha_, 1.0);

  scan_timeout_sec_ = this->declare_parameter("scan_timeout_sec", scan_timeout_sec_);
  strict_cone_width_ =
    std::max(0.05, this->declare_parameter("strict_cone_width", strict_cone_width_));
  finish_zero_cone_sec_ =
    std::max(0.10, this->declare_parameter("finish_zero_cone_sec", finish_zero_cone_sec_));
  finish_no_road_sec_ =
    std::max(0.10, this->declare_parameter("finish_no_road_sec", finish_no_road_sec_));
  finish_extended_no_road_sec_ = std::max(
    finish_no_road_sec_,
    this->declare_parameter("finish_extended_no_road_sec", finish_extended_no_road_sec_));
  exit_glide_sec_ =
    std::max(0.0, this->declare_parameter("exit_glide_sec", exit_glide_sec_));
  exit_glide_speed_ =
    std::clamp(this->declare_parameter("exit_glide_speed", exit_glide_speed_), 0.05, 0.22);
  exit_stop_obstacle_dist_ =
    std::max(0.12, this->declare_parameter("exit_stop_obstacle_dist", exit_stop_obstacle_dist_));
  min_track_points_ = static_cast<size_t>(std::max<int64_t>(
    1, this->declare_parameter("min_track_points", static_cast<int64_t>(min_track_points_))));
  finish_empty_frames_ = static_cast<size_t>(std::max<int64_t>(
    1, this->declare_parameter("finish_empty_frames", static_cast<int64_t>(finish_empty_frames_))));
  linear_sign_ = this->declare_parameter("linear_sign", linear_sign_);
  angular_sign_ = this->declare_parameter("angular_sign", angular_sign_);
  lidar_yaw_offset_rad_ = this->declare_parameter("lidar_yaw_offset_rad", lidar_yaw_offset_rad_);

  auto qos = rclcpp::SensorDataQoS();
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", qos, std::bind(&ConeDriver::scanCallback, this, std::placeholders::_1));

  cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

  safety_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(25),
    std::bind(&ConeDriver::safetyTimerCallback, this));

  RCLCPP_INFO(
    this->get_logger(),
    "cone_driver started: FOV +/-%.1f deg, max_range=%.2fm, road_gap=[%.2f..%.2fm], cruise=%.2fm/s (linear_sign=%.1f, angular_sign=%.1f)",
    fov_rad_ * 180.0 / M_PI, max_range_, road_min_width_, road_max_width_, cruise_speed_,
    linear_sign_, angular_sign_);
}

void ConeDriver::safetyTimerCallback()
{
  if (finished_) {
    current_linear_cmd_ = 0.0;
    current_angular_cmd_ = 0.0;
    publishCommand(0.0, 0.0);
    return;
  }
  if (!has_scan_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for /scan...");
    current_linear_cmd_ = 0.0;
    current_angular_cmd_ = 0.0;
    publishCommand(0.0, 0.0);
    return;
  }
  const double elapsed = (this->now() - last_scan_time_).seconds();
  if (elapsed > scan_timeout_sec_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Scan timeout (%.2fs > %.2fs). Stopping.", elapsed, scan_timeout_sec_);
    current_linear_cmd_ = 0.0;
    current_angular_cmd_ = 0.0;
    publishCommand(0.0, 0.0);
    return;
  }

  if (exiting_track_) {
    const double exit_elapsed = (this->now() - exit_start_time_).seconds();
    if (exit_elapsed >= exit_glide_sec_) {
      finished_ = true;
      exiting_track_ = false;
      target_linear_cmd_ = 0.0;
      target_angular_cmd_ = 0.0;
      current_linear_cmd_ = 0.0;
      current_angular_cmd_ = 0.0;
      RCLCPP_INFO(
        this->get_logger(),
        "Exited cone road completely (%.2fs glide) -> Stopping robot.", exit_elapsed);
      publishCommand(0.0, 0.0);
      return;
    }
  } else if (has_entered_track_ && zero_cone_timer_active_) {
    const double zero_elapsed = (this->now() - zero_cone_start_time_).seconds();
    if (zero_elapsed >= finish_zero_cone_sec_) {
      finished_ = true;
      target_linear_cmd_ = 0.0;
      target_angular_cmd_ = 0.0;
      current_linear_cmd_ = 0.0;
      current_angular_cmd_ = 0.0;
      RCLCPP_INFO(
        this->get_logger(),
        "Exited cone road (0 live cones for %.2fs) -> Stopping immediately.", zero_elapsed);
      publishCommand(0.0, 0.0);
      return;
    }
  } else if (has_entered_track_ && no_road_timer_active_) {
    const double no_road_elapsed = (this->now() - no_road_start_time_).seconds();
    if (no_road_elapsed >= finish_no_road_sec_) {
      if (exit_glide_sec_ <= 1e-3) {
        finished_ = true;
        target_linear_cmd_ = 0.0;
        target_angular_cmd_ = 0.0;
        current_linear_cmd_ = 0.0;
        current_angular_cmd_ = 0.0;
        RCLCPP_INFO(
          this->get_logger(),
          "Exited cone road (no live cone road for %.2fs) -> Stopping immediately.",
          no_road_elapsed);
        publishCommand(0.0, 0.0);
        return;
      }
      exiting_track_ = true;
      exit_start_time_ = this->now();
      target_linear_cmd_ = exit_glide_speed_;
      target_angular_cmd_ = 0.0;
      RCLCPP_INFO(
        this->get_logger(),
        "Cone road ended (no cone road for %.2fs) -> Gliding straight %.2fs to exit cleanly.",
        no_road_elapsed, exit_glide_sec_);
    }
  }

  // Smooth 40 Hz interpolation between 5 Hz LiDAR updates for continuous silky curves.
  constexpr double kInterpAlpha = 0.22;
  current_linear_cmd_ += kInterpAlpha * (target_linear_cmd_ - current_linear_cmd_);
  current_angular_cmd_ += kInterpAlpha * (target_angular_cmd_ - current_angular_cmd_);
  publishCommand(current_linear_cmd_, current_angular_cmd_);
}

void ConeDriver::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  const rclcpp::Time now = this->now();
  const double dt = has_scan_ ? std::clamp((now - prev_scan_time_).seconds(), 0.0, 0.5) : 0.0;
  prev_scan_time_ = now;
  last_scan_time_ = now;
  has_scan_ = true;

  if (finished_) {
    publishCommand(0.0, 0.0);
    return;
  }

  const auto points = extractFrontPoints(msg);
  std::vector<ScanPoint> cone_points;
  const auto observed_cones = clusterCones(points, cone_points);

  if (dt > 1e-4 && dt < 0.6) {
    if (std::fabs(current_angular_cmd_) > 0.35) {
      if (turn_accum_rad_ * current_angular_cmd_ < 0.0) {
        turn_accum_rad_ = 0.0;
      }
      turn_accum_rad_ += current_angular_cmd_ * dt;
    } else {
      turn_accum_rad_ *= std::max(0.0, 1.0 - 2.0 * dt);
    }
  }

  // Motion-compensated short-term cone persistence (0.45s) so 1-frame thin cone dropouts
  // never break road detection or cause sudden goal jumps, with 0 lag on new S-bend cones.
  if (dt > 1e-4) {
    const double v = current_linear_cmd_;
    const double w = current_angular_cmd_;
    const double c_rot = std::cos(-w * dt);
    const double s_rot = std::sin(-w * dt);
    auto shift_pt = [&](double px, double py, double & ox, double & oy) {
      const double dx = px - v * dt;
      ox = c_rot * dx - s_rot * py;
      oy = s_rot * dx + c_rot * py;
    };
    for (auto & rc : remembered_cones_) {
      double nx = 0.0, ny = 0.0;
      shift_pt(rc.cluster.cx, rc.cluster.cy, nx, ny);
      rc.cluster.cx = nx;
      rc.cluster.cy = ny;
      rc.cluster.center_angle = std::atan2(ny, nx);
      rc.cluster.center_range = std::hypot(nx, ny);
      shift_pt(rc.cluster.left_edge.x, rc.cluster.left_edge.y, nx, ny);
      rc.cluster.left_edge.x = nx;
      rc.cluster.left_edge.y = ny;
      rc.cluster.left_edge.angle = std::atan2(ny, nx);
      rc.cluster.left_edge.range = std::hypot(nx, ny);
      shift_pt(rc.cluster.right_edge.x, rc.cluster.right_edge.y, nx, ny);
      rc.cluster.right_edge.x = nx;
      rc.cluster.right_edge.y = ny;
      rc.cluster.right_edge.angle = std::atan2(ny, nx);
      rc.cluster.right_edge.range = std::hypot(nx, ny);
    }
  }
  for (const auto & obs : observed_cones) {
    bool merged = false;
    for (auto & rc : remembered_cones_) {
      if (std::hypot(rc.cluster.cx - obs.cx, rc.cluster.cy - obs.cy) <= 0.14) {
        rc.cluster = obs;
        rc.last_seen = now;
        merged = true;
        break;
      }
    }
    if (!merged) {
      remembered_cones_.push_back(RememberedCone{obs, now});
    }
  }
  remembered_cones_.erase(
    std::remove_if(
      remembered_cones_.begin(), remembered_cones_.end(),
      [&](const RememberedCone & rc) {
        const double age = (now - rc.last_seen).seconds();
        // Keep cones down to -0.10m behind LiDAR so wheels (3cm behind) & rear body (9cm behind)
        // still avoid the cone base even after the LiDAR itself has passed the cone.
        return age > cone_persist_sec_ || rc.cluster.cx < -0.10 ||
               rc.cluster.center_range > max_range_ + 0.08;
      }),
    remembered_cones_.end());

  std::vector<ConeCluster> all_cones;
  std::vector<ConeCluster> cones;
  all_cones.reserve(remembered_cones_.size());
  cones.reserve(remembered_cones_.size());
  for (const auto & rc : remembered_cones_) {
    all_cones.push_back(rc.cluster);
    if (rc.cluster.cx >= -0.02 && std::fabs(rc.cluster.center_angle) <= fov_rad_) {
      cones.push_back(rc.cluster);
    }
  }
  std::sort(
    cones.begin(), cones.end(),
    [](const ConeCluster & a, const ConeCluster & b) {return a.center_angle < b.center_angle;});

  const double front_min_dist = computeFrontConeDistance(cones);

  // If already in exit-glide phase, ignore any non-cone obstacles ahead and glide straight
  // out of the last two cones, stopping early only if an obstacle is dangerously close (<0.20m).
  if (exiting_track_) {
    const double exit_elapsed = (now - exit_start_time_).seconds();
    if (exit_elapsed >= exit_glide_sec_ || front_min_dist <= exit_stop_obstacle_dist_) {
      finished_ = true;
      exiting_track_ = false;
      target_linear_cmd_ = 0.0;
      target_angular_cmd_ = 0.0;
      current_linear_cmd_ = 0.0;
      current_angular_cmd_ = 0.0;
      RCLCPP_INFO(
        this->get_logger(),
        "Exited cone road completely (elapsed=%.2fs, front=%.2fm) -> Stopping robot.",
        exit_elapsed, std::isfinite(front_min_dist) ? front_min_dist : max_range_);
      publishCommand(0.0, 0.0);
      return;
    }
    target_linear_cmd_ = exit_glide_speed_;
    target_angular_cmd_ = 0.0;
    last_linear_cmd_ = exit_glide_speed_;
    last_angular_cmd_ = 0.0;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 300,
      "[EXIT_GLIDE] Exiting cone road (%.2f/%.2fs), front=%.2fm -> v=%.2f, w=0.00",
      exit_elapsed, exit_glide_sec_,
      std::isfinite(front_min_dist) ? front_min_dist : max_range_,
      exit_glide_speed_ * linear_sign_);
    return;
  }

  // Live strict cone count ahead of the robot (width <= 16cm, cx >= 12cm):
  // ignores wide walls/boxes/AC AND ignores the last 2 cones once the robot passes them.
  size_t live_strict_cone_count = 0;
  for (const auto & c : observed_cones) {
    if (c.width <= strict_cone_width_ && c.cx >= 0.12) {
      ++live_strict_cone_count;
    }
  }

  // Persistent strict cone road check: avoids mid-track false stops when 1 thin cone flickers.
  std::vector<ConeCluster> strict_cones;
  for (const auto & c : cones) {
    if (c.width <= strict_cone_width_) {
      strict_cones.push_back(c);
    }
  }
  const GateResult strict_gate =
    (strict_cones.size() >= 2) ? findBestRoadGate(strict_cones, front_min_dist) : GateResult{};
  const bool has_true_cone_road = strict_gate.found_road;

  const GateResult gate = cones.empty() ? GateResult{} : findBestRoadGate(cones, front_min_dist);

  if (updateTrackState(cone_points.size(), live_strict_cone_count, has_true_cone_road)) {
    if (finished_) {
      target_linear_cmd_ = 0.0;
      target_angular_cmd_ = 0.0;
      current_linear_cmd_ = 0.0;
      current_angular_cmd_ = 0.0;
      publishCommand(0.0, 0.0);
      return;
    }
    // Transitioned to exit-glide: drive straight out of the final cone pair before stopping.
    target_linear_cmd_ = exit_glide_speed_;
    target_angular_cmd_ = 0.0;
    last_linear_cmd_ = exit_glide_speed_;
    last_angular_cmd_ = 0.0;
    return;
  }

  if (cones.empty()) {
    pivot_dir_ = 0;
    pivot_accum_rad_ = 0.0;
    filtered_target_angle_ *= 0.5;
    last_angular_cmd_ *= 0.5;
    const double slow_speed = cruise_speed_ * 0.5;
    last_linear_cmd_ = slow_speed;
    target_linear_cmd_ = slow_speed;
    target_angular_cmd_ = last_angular_cmd_;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 500,
      "No front cones within %.2fm -> linear=%.2f, angular=%.2f",
      max_range_, slow_speed * linear_sign_, last_angular_cmd_ * angular_sign_);
    return;
  }

  if (!has_filtered_target_) {
    filtered_target_angle_ = gate.target_angle;
    has_filtered_target_ = true;
  } else {
    const double delta = std::fabs(gate.target_angle - filtered_target_angle_);
    const double alpha = (front_min_dist < front_slow_dist_ || (front_min_dist < 0.50 && delta >= 0.45)) ?
      fast_target_alpha_ : target_alpha_;
    filtered_target_angle_ =
      alpha * gate.target_angle + (1.0 - alpha) * filtered_target_angle_;
  }

  // Pass the smoothed gate (backed by 0.45s persistent cones) to DWA for immediate S-bend response.
  GateResult smoothed_gate = gate;
  const double goal_dist = std::clamp(std::hypot(gate.goal_x, gate.goal_y), 0.30, 0.70);
  smoothed_gate.target_angle = filtered_target_angle_;
  smoothed_gate.goal_x = goal_dist * std::cos(filtered_target_angle_);
  smoothed_gate.goal_y = goal_dist * std::sin(filtered_target_angle_);

  // Autonomous DWA trajectory rollout: simulate candidate (v, w) arcs against cone-only LiDAR points
  // and persistent cones (including cones beside the wheels 3cm behind the LiDAR).
  DriveCommand cmd = selectSafeTrajectory(cone_points, all_cones, smoothed_gate);

  if (cmd.is_pivot) {
    if (pivot_dir_ == 0) {
      pivot_dir_ = (cmd.angular_z >= 0.0) ? 1 : -1;
      pivot_accum_rad_ = 0.0;
    }
    pivot_accum_rad_ += std::fabs(last_angular_cmd_) * 0.2;
    if (pivot_accum_rad_ >= 1.35) {
      // Never allow a 180-deg U-turn: exit pivot and crawl forward smoothly.
      cmd.is_pivot = false;
      cmd.linear_x = cruise_speed_ * 0.30;
      cmd.angular_z = pivot_dir_ * pivot_angular_speed_ * 0.5;
      pivot_dir_ = 0;
      pivot_accum_rad_ = 0.0;
    } else {
      cmd.linear_x = 0.0;
      cmd.angular_z = pivot_dir_ * std::max(pivot_angular_speed_, std::fabs(cmd.angular_z));
    }
  } else {
    pivot_dir_ = 0;
    pivot_accum_rad_ = 0.0;
  }

  const double desired_angular = std::clamp(cmd.angular_z, -max_angular_speed_, max_angular_speed_);
  const double step_limit =
    (cmd.is_pivot || front_min_dist < front_slow_dist_ || std::fabs(filtered_target_angle_) > 0.35) ?
    std::max(1.60, max_angular_step_ * 2.5) : max_angular_step_;
  const double angular_cmd = std::clamp(
    desired_angular, last_angular_cmd_ - step_limit, last_angular_cmd_ + step_limit);
  last_angular_cmd_ = angular_cmd;

  // Publish via 20 Hz smoother so transitions between DWA arcs are continuous.
  const double final_linear = cmd.is_pivot ? 0.0 : cmd.linear_x;
  last_linear_cmd_ = final_linear;
  target_linear_cmd_ = final_linear;
  target_angular_cmd_ = angular_cmd;

  const double clamped_v =
    std::clamp(final_linear, 0.0, max_linear_speed_) * linear_sign_;
  const double clamped_w = std::clamp(
    angular_cmd * angular_sign_, -max_angular_speed_, max_angular_speed_);
  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 500,
    "[%s] Cones=%zu, road=%.2fm (%s), front=%.2fm, clear=%.2fm, raw=%.1f/filt=%.1f deg -> v=%.2f, w=%.2f",
    cmd.is_pivot ? "DWA_PIVOT" : "DWA_DRIVE",
    cones.size(), gate.euc_gap, gate.found_road ? "ROAD" : "FALLBACK",
    std::isfinite(front_min_dist) ? front_min_dist : max_range_,
    cmd.min_clearance, gate.target_angle * 180.0 / M_PI,
    filtered_target_angle_ * 180.0 / M_PI, clamped_v, clamped_w);
}

bool ConeDriver::updateTrackState(
  size_t valid_point_count, size_t live_strict_cone_count, bool has_true_cone_road)
{
  const rclcpp::Time now = this->now();
  if (valid_point_count >= min_track_points_ && has_true_cone_road) {
    if (!has_entered_track_) {
      RCLCPP_INFO(
        this->get_logger(), "Entered cone road (%zu points).", valid_point_count);
    }
    has_entered_track_ = true;
  }

  if (!has_entered_track_) {
    return false;
  }

  if (live_strict_cone_count >= 1) {
    zero_cone_timer_active_ = false;
  } else {
    if (!zero_cone_timer_active_) {
      zero_cone_timer_active_ = true;
      zero_cone_start_time_ = now;
    }
    if ((now - zero_cone_start_time_).seconds() >= finish_zero_cone_sec_) {
      finished_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "Exited cone road (0 live cones for %.2fs) -> Stopping immediately.",
        finish_zero_cone_sec_);
      return true;
    }
  }

  // Even if narrow obstacles/walls remain ahead, if no true cone road exists continuously
  // for finish_extended_no_road_sec_ (2.0s) while driving straight (not actively turning a bend), stop cleanly.
  if (has_true_cone_road || std::fabs(current_angular_cmd_) > 0.35) {
    extended_no_road_timer_active_ = false;
  } else {
    if (!extended_no_road_timer_active_) {
      extended_no_road_timer_active_ = true;
      extended_no_road_start_time_ = now;
    }
    if ((now - extended_no_road_start_time_).seconds() >= finish_extended_no_road_sec_) {
      finished_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "Exited cone road (no road gate for %.2fs) -> Stopping immediately.",
        finish_extended_no_road_sec_);
      return true;
    }
  }

  // Even if narrow obstacles/walls remain ahead (live_strict_cone_count >= 2), if no true cone road
  // exists continuously for finish_extended_no_road_sec_ (2.2s), stop before reaching the wall.
  if (has_true_cone_road) {
    extended_no_road_timer_active_ = false;
  } else {
    if (!extended_no_road_timer_active_) {
      extended_no_road_timer_active_ = true;
      extended_no_road_start_time_ = now;
    }
    if ((now - extended_no_road_start_time_).seconds() >= finish_extended_no_road_sec_) {
      finished_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "Exited cone road (no road gate for %.2fs) -> Stopping immediately.",
        finish_extended_no_road_sec_);
      return true;
    }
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
      points.push_back(ScanPoint{
        norm_angle, dist, dist * std::cos(norm_angle), dist * std::sin(norm_angle)});
    }
  }

  std::sort(
    points.begin(), points.end(),
    [](const ScanPoint & a, const ScanPoint & b) {return a.angle < b.angle;});

  return points;
}

std::vector<ConeDriver::ConeCluster> ConeDriver::clusterCones(
  const std::vector<ScanPoint> & points,
  std::vector<ScanPoint> & cone_points_out) const
{
  cone_points_out.clear();

  struct RawCluster
  {
    ScanPoint right_edge;
    ScanPoint left_edge;
    double sum_x{0.0};
    double sum_y{0.0};
    size_t count{0};
    size_t start_idx{0};
    size_t end_idx{0};
  };

  std::vector<RawCluster> raw_clusters;
  for (size_t idx = 0; idx < points.size(); ++idx) {
    const auto & pt = points[idx];
    if (raw_clusters.empty()) {
      raw_clusters.push_back(RawCluster{pt, pt, pt.x, pt.y, 1, idx, idx});
      continue;
    }
    const auto & prev = raw_clusters.back().left_edge;
    const double dist = std::hypot(pt.x - prev.x, pt.y - prev.y);
    if (dist <= cluster_dist_) {
      auto & cur = raw_clusters.back();
      cur.left_edge = pt;
      cur.sum_x += pt.x;
      cur.sum_y += pt.y;
      ++cur.count;
      cur.end_idx = idx;
    } else {
      raw_clusters.push_back(RawCluster{pt, pt, pt.x, pt.y, 1, idx, idx});
    }
  }

  // Strictly keep ONLY cone-sized clusters (count >= min_cluster_points_ && width <= max_cone_width_);
  // never fall back to wide walls, desks, boxes, or single-point stray reflections.
  std::vector<ConeCluster> cone_sized;
  for (const auto & rc : raw_clusters) {
    const double cx = rc.sum_x / static_cast<double>(rc.count);
    const double cy = rc.sum_y / static_cast<double>(rc.count);
    const double width =
      std::hypot(rc.left_edge.x - rc.right_edge.x, rc.left_edge.y - rc.right_edge.y);
    if (rc.count >= min_cluster_points_ && width <= max_cone_width_) {
      cone_sized.push_back(ConeCluster{
        rc.right_edge, rc.left_edge, cx, cy, std::atan2(cy, cx), std::hypot(cx, cy), width,
        rc.count});
      for (size_t k = rc.start_idx; k <= rc.end_idx; ++k) {
        cone_points_out.push_back(points[k]);
      }
    }
  }

  std::sort(
    cone_sized.begin(), cone_sized.end(),
    [](const ConeCluster & a, const ConeCluster & b) {return a.center_angle < b.center_angle;});
  return cone_sized;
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

double ConeDriver::computeFrontConeDistance(const std::vector<ConeCluster> & cones) const
{
  double min_dist = std::numeric_limits<double>::infinity();
  for (const auto & c : cones) {
    if (c.cx <= 0.05) {
      continue;
    }
    if (std::fabs(c.center_angle) <= front_check_half_angle_) {
      min_dist = std::min(min_dist, c.center_range);
    } else if (std::fabs(c.center_angle) <= 0.56 && std::fabs(c.cy) <= 0.21) {
      // Catch outer-bend cones (40cm spacing -> |cy| <= 0.20m) using cones alone,
      // while never false-triggering on straight-road side cones (|cy| ~ 0.295m).
      min_dist = std::min(min_dist, c.cx);
    }
  }
  return min_dist;
}

ConeDriver::DriveCommand ConeDriver::selectSafeTrajectory(
  const std::vector<ScanPoint> & points,
  const std::vector<ConeCluster> & cones,
  const GateResult & gate) const
{
  const double gx = gate.goal_x;
  const double gy = gate.goal_y;
  const double init_goal_dist = std::hypot(gx, gy);

  const int num_steps = std::max(1, static_cast<int>(std::round(sim_time_ / sim_dt_)));
  const double abs_goal = std::fabs(gate.target_angle);
  const double front_dist = computeFrontMinDistance(points);
  double min_cone_dist = max_range_;
  for (const auto & pt : points) {
    if (pt.x > -0.05 && pt.range < min_cone_dist) {
      min_cone_dist = pt.range;
    }
  }
  for (const auto & c : cones) {
    if (c.cx > -0.08 && c.center_range < min_cone_dist) {
      min_cone_dist = c.center_range;
    }
  }

  // Fast differential-drive profile (TurtleBot3 Burger hardware max: 0.22 m/s, 2.84 rad/s):
  // 1) Straight / gentle diagonal (|goal| <= 12.6 deg & min_cone_dist > 20cm): hold full 0.22 m/s.
  // 2) Bend: keep brisk speed (0.12..0.20 m/s) with full 2.84 rad/s angular authority.
  const double goal_dist_sq = std::max(0.08, gx * gx + gy * gy);
  const bool in_diagonal_band = (abs_goal <= 0.22 && min_cone_dist > 0.20);

  double auto_v_target = cruise_speed_;
  double auto_w_max = max_angular_speed_;
  if (in_diagonal_band) {
    const double diag_ratio = abs_goal / 0.22;
    auto_v_target = cruise_speed_ * (1.0 - 0.04 * diag_ratio);  // 0.21..0.22 m/s (full speed)
    auto_w_max = 0.50 + 0.70 * diag_ratio;                      // 0.50..1.20 rad/s
  } else {

    const double bend_urgency = std::max(
      std::clamp((abs_goal - 0.15) / 0.45, 0.0, 1.0),
      std::clamp((0.35 - min_cone_dist) / 0.15, 0.0, 1.0));
    auto_w_max = std::clamp(
      1.60 + (max_angular_speed_ - 1.60) * bend_urgency, 1.60, max_angular_speed_);
  }

  const double v_candidates[] = {
    cruise_speed_,

  };
  constexpr int kNumW = 31;
  const bool straight_section = (abs_goal <= 0.14 && front_dist > front_slow_dist_);

  bool found_forward = false;
  double best_score = -std::numeric_limits<double>::infinity();
  DriveCommand best_cmd;

  for (double v : v_candidates) {
    // On straight sections use gentle Pure-Pursuit; on bends use responsive proportional
    // turn rate (2.1 * target_angle) so the robot curves smoothly through the center without hugging the inner cone.
    const double w_ideal = in_diagonal_band ?
      std::clamp((2.0 * v * gy) / goal_dist_sq, -auto_w_max, auto_w_max) :
      std::clamp(2.1 * gate.target_angle, -auto_w_max, auto_w_max);

    for (int wi = 0; wi < kNumW; ++wi) {
      const double w =
        -auto_w_max +
        (2.0 * auto_w_max * static_cast<double>(wi)) / static_cast<double>(kNumW - 1);

      // On a real bend (|goal| > 26 deg), never drive forward while turning strongly OPPOSITE
      // to the bend; if all same-direction forward arcs are blocked, fall back to DWA_PIVOT.
      if (abs_goal > 0.45 && w * gate.target_angle < -0.15) {
        continue;
      }

      // Simulate motion around the wheel axle (2.5cm behind the LiDAR at the center of the 15x15cm body).
      double ax = -lidar_forward_offset_;
      double ay = 0.0;
      double theta = 0.0;
      double min_clear = max_range_;
      bool collided = false;

      // Exact distance from a cone center to the 15x15cm robot body rectangle centered at LiDAR (x, y).
      auto box_dist_to_pt = [&](double x, double y, double c_th, double s_th, double px, double py) {
        const double dx = px - x;
        const double dy = py - y;
        const double bx = c_th * dx + s_th * dy;
        const double by = -s_th * dx + c_th * dy;
        const double ex = std::max(0.0, std::fabs(bx) - robot_half_length_);
        const double ey = std::max(0.0, std::fabs(by) - robot_half_width_);
        return std::hypot(ex, ey);
      };

      for (int step = 0; step < num_steps; ++step) {
        ax += v * std::cos(theta) * sim_dt_;
        ay += v * std::sin(theta) * sim_dt_;
        theta += w * sim_dt_;

        const double c_th = std::cos(theta);
        const double s_th = std::sin(theta);
        const double x = ax + lidar_forward_offset_ * c_th;
        const double y = ay + lidar_forward_offset_ * s_th;

        for (const auto & pt : points) {
          const double d = box_dist_to_pt(x, y, c_th, s_th, pt.x, pt.y);
          if (d < min_clear) {
            min_clear = d;
          }
          const double d0 = box_dist_to_pt(0.0, 0.0, 1.0, 0.0, pt.x, pt.y);
          if (d < cone_base_radius_ && d < d0 - 0.005) {
            collided = true;
            break;
          }
        }
        if (!collided) {
          for (const auto & c : cones) {
            const double d = box_dist_to_pt(x, y, c_th, s_th, c.cx, c.cy);
            if (d < min_clear) {
              min_clear = d;
            }
            const double d0 = box_dist_to_pt(0.0, 0.0, 1.0, 0.0, c.cx, c.cy);
            if (d < cone_base_radius_ && d < d0 - 0.005) {
              collided = true;
              break;
            }
          }
        }
        if (collided) {
          break;
        }
      }

      if (collided) {
        continue;
      }

      const double end_x = ax + lidar_forward_offset_ * std::cos(theta);
      const double end_y = ay + lidar_forward_offset_ * std::sin(theta);
      const double end_goal_dist = std::hypot(gx - end_x, gy - end_y);
      const double progress = init_goal_dist - end_goal_dist;
      const double goal_bearing = std::atan2(gy - end_y, gx - end_x);
      const double heading_err = std::fabs(normalizeAngle(goal_bearing - theta));
      // At exact center of 50cm road, box_dist to each cone center is 0.25 - 0.075 = 0.175m.
      const double capped_clear = std::min(min_clear, 0.175);

      // Smooth speed matching: near-max on diagonals, modulated on S-bends.
      const double w_ratio = std::clamp(std::fabs(w) / max_angular_speed_, 0.0, 1.0);
      const double target_v =
        in_diagonal_band ? auto_v_target : (auto_v_target * std::max(0.75, 1.0 - 0.25 * w_ratio));
      const double speed_match =
        1.0 - std::fabs(v - target_v) / std::max(1e-3, cruise_speed_);

      const double w_diff =
        std::fabs(w - last_angular_cmd_) / std::max(0.1, max_angular_speed_);
      const double v_diff =
        std::fabs(v - last_linear_cmd_) / std::max(0.05, cruise_speed_);
      const double smooth_cost = 0.65 * w_diff + 0.35 * v_diff;
      const double curve_err =
        std::fabs(w - w_ideal) / std::max(0.35, auto_w_max);
      const double straight_turn_penalty =
        straight_section ? (0.35 * w_ratio) : 0.0;
      // Soft repulsion below 15.5cm body-to-cone-center so bends stay centered (~17.5cm)
      // instead of cutting/hugging the inner corner cone.
      const double close_cone_penalty = 6.5 * std::max(0.0, 0.155 - min_clear);

      const double score =
        weight_goal_ * progress -
        weight_heading_ * heading_err +
        weight_clearance_ * capped_clear -
        close_cone_penalty +
        weight_speed_ * speed_match -
        weight_smooth_ * smooth_cost -
        weight_curve_ * curve_err -
        straight_turn_penalty;

      if (score > best_score) {
        found_forward = true;
        best_score = score;
        best_cmd.linear_x = v;
        best_cmd.angular_z = w;
        best_cmd.min_clearance = min_clear;
        best_cmd.is_pivot = false;
      }
    }
  }

  if (found_forward) {
    return best_cmd;
  }

  // No collision-free forward arc exists: rotate in place toward the road goal.
  DriveCommand pivot_cmd;
  pivot_cmd.linear_x = 0.0;
  pivot_cmd.angular_z = (gate.target_angle >= 0.0) ? pivot_angular_speed_ : -pivot_angular_speed_;
  pivot_cmd.min_clearance = computeFrontMinDistance(points);
  pivot_cmd.is_pivot = true;
  return pivot_cmd;
}

ConeDriver::GateResult ConeDriver::findBestRoadGate(
  const std::vector<ConeCluster> & cones,
  double front_min_dist) const
{
  GateResult result;
  if (cones.empty()) {
    return result;
  }

  // Only treat the front as blocked once we actually reach the outer bend wall (<0.40m),
  // matching the 14:21 run that passed every bend without premature exits.
  const bool front_blocked = (front_min_dist < 0.40);

  auto is_gate_clear = [&](size_t idx1, size_t idx2, double mx, double my, double euc_gap) {
    // Reject pair if any third cone sits inside the gate opening near its midpoint.
    const double clear_radius = std::max(0.14, 0.35 * euc_gap);
    for (size_t k = 0; k < cones.size(); ++k) {
      if (k == idx1 || k == idx2) {
        continue;
      }
      if (std::hypot(cones[k].cx - mx, cones[k].cy - my) < clear_radius) {
        return false;
      }
    }
    return true;
  };

  auto search_tier = [&](
    double min_euc, double max_euc, double min_perp, double min_facing,
    bool allow_steep_same_side, GateResult & out)
  {
    bool found = false;
    double best_score = -std::numeric_limits<double>::infinity();
    const double eff_angle_penalty = (front_blocked || allow_steep_same_side) ? 0.04 : angle_penalty_;

    for (size_t i = 0; i < cones.size(); ++i) {
      for (size_t j = i + 1; j < cones.size(); ++j) {
        const auto & c1 = cones[i];
        const auto & c2 = cones[j];

        const double dx = c2.cx - c1.cx;
        const double dy = c2.cy - c1.cy;
        const double euc_gap = std::hypot(dx, dy);
        if (euc_gap < min_euc || euc_gap > max_euc) {
          continue;
        }

        const double mx = 0.5 * (c1.cx + c2.cx);
        const double my = 0.5 * (c1.cy + c2.cy);
        const double mid_dist = std::hypot(mx, my);
        if (mid_dist < 0.08 || !is_gate_clear(i, j, mx, my, euc_gap)) {
          continue;
        }

        const double cart_mid_angle = std::atan2(my, mx);
        const double steer_angle = cart_mid_angle;
        const bool straddles_center = (c1.cy * c2.cy < 0.0);

        // In Pass 1 (forward-road search), exclude ALL steep-angle pairs (>31.5 deg) so a
        // side-wall gap or diagonal can never steal the turn from the real forward road.
        if (!allow_steep_same_side && std::fabs(steer_angle) > 0.55) {
          continue;
        }

        // When front is blocked by the bend's outer wall, never pick a straight-ahead
        // pair sitting at/behind that wall; force selection of the real bend gate.
        if (
          front_blocked &&
          std::fabs(steer_angle) <= front_check_half_angle_ &&
          mid_dist >= front_min_dist - 0.04)
        {
          continue;
        }

        // Never allow a 180-deg U-turn during continuous DWA_DRIVE turns:
        // if already turned >= 100 deg (1.75 rad) in one direction, reject further sharp turns (>25 deg) in that same direction.
        if (
          std::fabs(turn_accum_rad_) >= 1.75 &&
          steer_angle * turn_accum_rad_ > 0.0 &&
          std::fabs(steer_angle) > 0.44)
        {
          continue;
        }

        const double perp_width =
          std::fabs(-dx * std::sin(cart_mid_angle) + dy * std::cos(cart_mid_angle));
        const double facing_ratio = (euc_gap > 1e-6) ? (perp_width / euc_gap) : 0.0;

        if (perp_width >= min_perp && facing_ratio >= min_facing) {
          // Prefer true road width (~58cm) over narrower wall gaps (~40-52cm) and wider diagonals (>61.5cm).
          double score =
            euc_gap - 2.0 * std::fabs(euc_gap - target_road_width_) +
            0.35 * facing_ratio +
            (!front_blocked && straddles_center ? 0.25 : 0.0) -
            dist_penalty_ * mid_dist - eff_angle_penalty * std::fabs(steer_angle);
          if (
            !front_blocked && has_filtered_target_ &&
            std::fabs(steer_angle - filtered_target_angle_) <= 0.35)
          {
            score += hysteresis_bonus_;
          }
          // Prevent violent +/-65 deg sign flips mid-turn: once committed to a sharp bend (>23 deg),
          // strongly prefer gates in the same turn direction even when front_blocked is true.
          if (
            has_filtered_target_ &&
            std::fabs(filtered_target_angle_) > 0.40 &&
            steer_angle * filtered_target_angle_ > 0.0)
          {
            score += 0.25;
          }
          if (score > best_score) {
            found = true;
            best_score = score;
            out.found_road = true;
            out.target_angle = steer_angle;
            out.goal_x = mx;
            out.goal_y = my;
            out.euc_gap = euc_gap;
            out.perp_width = perp_width;
          }
        }
      }
    }
    return found;
  };

  // Pass 1 (Forward road first, when not blocked): strictly prefer forward road gates and
  // exclude steep same-side wall gaps (>31.5 deg), including slightly wider straight pairs (up to 0.72m).
  if (!front_blocked) {
    if (search_tier(road_min_width_, road_max_width_, min_passable_perp_, min_gate_facing_ratio_, false, result)) {
      return result;
    }
    if (search_tier(road_min_width_, fallback_max_width_, 0.16, 0.25, false, result)) {
      return result;
    }
  }

  // Pass 2 (Real bend): ONLY unlock steep side gates (>31.5 deg) when approaching an outer bend

  if (front_min_dist < 0.62) {
    if (search_tier(road_min_width_, road_max_width_, min_passable_perp_, min_gate_facing_ratio_, true, result)) {
      return result;
    }
    if (search_tier(road_min_width_, fallback_max_width_, 0.16, 0.25, true, result)) {
      return result;
    }
  }

  // Tier 2.5: Wider passable cone-pair fallback (forward-only when front >= 0.62m).
  if (search_tier(fallback_min_width_, fallback_max_width_, 0.16, 0.25, front_min_dist < 0.62, result)) {
    result.found_road = false;
    return result;
  }

  // Tier 3: Corner fallback when no passable cone pair is visible yet.
  // If front is open (!front_blocked), keep driving straight instead of snapping to a side wall.
  result.found_road = false;
  if (!front_blocked) {
    result.target_angle = has_filtered_target_ ? (filtered_target_angle_ * 0.7) : 0.0;
    result.goal_x = 0.50 * std::cos(result.target_angle);
    result.goal_y = 0.50 * std::sin(result.target_angle);
    return result;
  }
  // Measure open angular span on left vs right using nearby cones (<0.70m) so distant
  // background cones don't fool the bend direction.
  double min_angle = fov_rad_;
  double max_angle = -fov_rad_;
  bool has_near = false;
  for (const auto & c : cones) {
    if (c.center_range <= 0.70) {
      min_angle = std::min(min_angle, c.right_edge.angle);
      max_angle = std::max(max_angle, c.left_edge.angle);
      has_near = true;
    }
  }
  const double right_span = has_near ? (min_angle - (-fov_rad_)) : (cones.front().right_edge.angle - (-fov_rad_));
  const double left_span = has_near ? (fov_rad_ - max_angle) : (fov_rad_ - cones.back().left_edge.angle);
  bool go_left = (left_span >= right_span);
  // Only lock previous turn direction if ALREADY committed to a sharp bend (>31.5 deg);
  // never let a small +/-10 deg straight-line wiggle override the actual open bend side!
  if (has_filtered_target_ && std::fabs(filtered_target_angle_) > 0.55) {
    go_left = (filtered_target_angle_ > 0.0);
  }
  constexpr double kMaxFallbackAngle = 1.05;  // +/-60 deg max to prevent violent +/-90 deg whips
  if (go_left) {
    result.target_angle =
      std::min(kMaxFallbackAngle, cones.back().left_edge.angle + corner_clearance_rad_);
  } else {
    result.target_angle =
      std::max(-kMaxFallbackAngle, cones.front().right_edge.angle - corner_clearance_rad_);
  }
  result.goal_x = 0.50 * std::cos(result.target_angle);
  result.goal_y = 0.50 * std::sin(result.target_angle);
  return result;
}

void ConeDriver::publishCommand(double linear_x, double angular_z)
{
  const double forward_speed = std::clamp(linear_x, 0.0, max_linear_speed_);
  const double signed_v =
    std::clamp(forward_speed * linear_sign_, -max_linear_speed_, max_linear_speed_);
  const double clamped_w =
    std::clamp(angular_z * angular_sign_, -max_angular_speed_, max_angular_speed_);

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = this->now();
  cmd.twist.linear.x = signed_v;
  cmd.twist.angular.z = clamped_w;
  cmd_pub_->publish(cmd);
}



}  // namespace cone_drive

