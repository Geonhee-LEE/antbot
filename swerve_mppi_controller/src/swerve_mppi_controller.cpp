// Copyright 2026 Geonhee Lee
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "swerve_mppi_controller/swerve_mppi_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace swerve_mppi_controller
{

namespace
{
inline float clampf(float v, float lo, float hi)
{
  return std::max(lo, std::min(v, hi));
}

inline float normalizeAngle(float a)
{
  while (a > static_cast<float>(M_PI)) {a -= 2.0f * static_cast<float>(M_PI);}
  while (a < -static_cast<float>(M_PI)) {a += 2.0f * static_cast<float>(M_PI);}
  return a;
}
}  // namespace

template<typename T>
T SwerveMPPIController::declareOrGet(const std::string & suffix, const T & default_value)
{
  auto node = node_.lock();
  const std::string full = name_ + "." + suffix;
  if (!node->has_parameter(full)) {
    node->declare_parameter(full, rclcpp::ParameterValue(default_value));
  }
  T value;
  node->get_parameter(full, value);
  return value;
}

void SwerveMPPIController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  name_ = name;
  tf_buffer_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  time_steps_ = declareOrGet<int>("time_steps", 40);
  batch_size_ = declareOrGet<int>("batch_size", 2000);
  iteration_count_ = declareOrGet<int>("iteration_count", 1);
  model_dt_ = static_cast<float>(declareOrGet<double>("model_dt", 0.05));
  temperature_ = static_cast<float>(declareOrGet<double>("temperature", 0.2));

  vx_max_ = static_cast<float>(declareOrGet<double>("vx_max", 1.0));
  vx_min_ = static_cast<float>(declareOrGet<double>("vx_min", -0.5));
  vy_max_ = static_cast<float>(declareOrGet<double>("vy_max", 0.1));
  wz_max_ = static_cast<float>(declareOrGet<double>("wz_max", 1.5));

  vx_std_ = static_cast<float>(declareOrGet<double>("vx_std", 0.5));
  vy_std_ = static_cast<float>(declareOrGet<double>("vy_std", 0.05));
  wz_std_ = static_cast<float>(declareOrGet<double>("wz_std", 0.5));

  // log-MPPI
  use_nln_ = declareOrGet<bool>("use_nln", true);
  ln_sigma_ = static_cast<float>(declareOrGet<double>("ln_sigma", 0.6));

  // adaptive sampling
  adaptive_sampling_ = declareOrGet<bool>("adaptive_sampling", true);
  safety_vy_scale_ = static_cast<float>(declareOrGet<double>("safety_vy_scale", 0.25));

  // 4WIDS geometry / limits
  const auto mx = declareOrGet<std::vector<double>>(
    "module_x_offsets", std::vector<double>{0.265, 0.265, -0.265, -0.265});
  const auto my = declareOrGet<std::vector<double>>(
    "module_y_offsets", std::vector<double>{0.256, -0.256, 0.256, -0.256});
  if (mx.size() == 4) {for (int i = 0; i < 4; ++i) {module_x_[i] = static_cast<float>(mx[i]);}}
  if (my.size() == 4) {for (int i = 0; i < 4; ++i) {module_y_[i] = static_cast<float>(my[i]);}}
  wheel_radius_ = static_cast<float>(declareOrGet<double>("wheel_radius", 0.103));
  steering_angle_max_ = static_cast<float>(declareOrGet<double>("steering_angle_max", 0.959));
  steering_rate_max_ = static_cast<float>(declareOrGet<double>("steering_rate_max", 5.0));
  wheel_speed_max_ = static_cast<float>(declareOrGet<double>("wheel_speed_max", 50.0));
  steering_realign_threshold_ =
    static_cast<float>(declareOrGet<double>("steering_realign_threshold", 1.0));
  steering_smoothness_weight_ =
    static_cast<float>(declareOrGet<double>("steering_smoothness_weight", 1.0));
  steering_saturation_weight_ =
    static_cast<float>(declareOrGet<double>("steering_saturation_weight", 8.0));
  steering_realign_weight_ =
    static_cast<float>(declareOrGet<double>("steering_realign_weight", 15.0));
  enable_steering_flip_ = declareOrGet<bool>("enable_steering_flip", true);

  // MPPI-H switching
  mode_switching_enabled_ = declareOrGet<bool>("mode_switching_enabled", true);
  dist_error_threshold_ = static_cast<float>(declareOrGet<double>("dist_error_threshold", 0.5));
  yaw_error_threshold_ = static_cast<float>(declareOrGet<double>("yaw_error_threshold", 0.5));
  steer_std_ = static_cast<float>(declareOrGet<double>("steer_std", 0.3));
  drive_vel_std_ = static_cast<float>(declareOrGet<double>("drive_vel_std", 0.3));

  // DRA-MPPI risk
  risk_weight_ = static_cast<float>(declareOrGet<double>("risk_weight", 20.0));
  cp_threshold_ = static_cast<float>(declareOrGet<double>("cp_threshold", 0.9));
  risk_cost_threshold_ =
    static_cast<float>(declareOrGet<double>("risk_cost_threshold", 200.0));
  collision_cost_ = static_cast<float>(declareOrGet<double>("collision_cost", 1000.0));

  // PA-MPPI smoothness / progress
  du_weight_ = static_cast<float>(declareOrGet<double>("du_weight", 0.5));
  action_weight_ = static_cast<float>(declareOrGet<double>("action_weight", 0.0));
  progress_weight_ = static_cast<float>(declareOrGet<double>("progress_weight", 5.0));

  // classic critics
  goal_weight_ = static_cast<float>(declareOrGet<double>("goal_weight", 5.0));
  goal_angle_weight_ = static_cast<float>(declareOrGet<double>("goal_angle_weight", 3.0));
  goal_angle_threshold_ =
    static_cast<float>(declareOrGet<double>("goal_angle_threshold", 0.5));
  goal_reach_threshold_ =
    static_cast<float>(declareOrGet<double>("goal_reach_threshold", 1.2));
  goal_approach_speed_ =
    static_cast<float>(declareOrGet<double>("goal_approach_speed", 0.3));
  path_align_weight_ = static_cast<float>(declareOrGet<double>("path_align_weight", 2.0));
  obstacle_weight_ = static_cast<float>(declareOrGet<double>("obstacle_weight", 2.0));
  prefer_forward_weight_ =
    static_cast<float>(declareOrGet<double>("prefer_forward_weight", 15.0));
  crab_weight_ = static_cast<float>(declareOrGet<double>("crab_weight", 10.0));
  twirling_weight_ = static_cast<float>(declareOrGet<double>("twirling_weight", 2.0));
  heading_weight_ = static_cast<float>(declareOrGet<double>("heading_weight", 3.0));
  heading_align_threshold_ =
    static_cast<float>(declareOrGet<double>("heading_align_threshold", 1.0));

  prune_distance_ = static_cast<float>(declareOrGet<double>("prune_distance", 1.7));
  transform_tolerance_ = declareOrGet<double>("transform_tolerance", 0.1);
  consider_unknown_as_obstacle_ =
    declareOrGet<bool>("consider_unknown_as_obstacle", false);

  // output smoothing (anti-jerk)
  control_period_ = static_cast<float>(declareOrGet<double>("control_period", 0.05));
  vx_acc_lim_ = static_cast<float>(declareOrGet<double>("vx_acc_lim", 2.5));
  vy_acc_lim_ = static_cast<float>(declareOrGet<double>("vy_acc_lim", 2.5));
  wz_acc_lim_ = static_cast<float>(declareOrGet<double>("wz_acc_lim", 3.2));
  command_smoothing_ = static_cast<float>(declareOrGet<double>("command_smoothing", 0.6));

  visualize_ = declareOrGet<bool>("visualize", false);
  viz_trajectories_ = declareOrGet<int>("viz_trajectories", 30);

  control_sequence_.assign(time_steps_, Control{});
  control4d_.assign(time_steps_, std::array<float, 4>{{0.0f, 0.0f, 0.0f, 0.0f}});
  const size_t n = static_cast<size_t>(batch_size_) * static_cast<size_t>(time_steps_);
  noise_vx_.assign(n, 0.0f);
  noise_vy_.assign(n, 0.0f);
  noise_wz_.assign(n, 0.0f);
  noise_fls_.assign(n, 0.0f);
  noise_rrs_.assign(n, 0.0f);
  noise_flv_.assign(n, 0.0f);
  noise_rrv_.assign(n, 0.0f);
  costs_.assign(batch_size_, 0.0f);
  rng_.seed(std::random_device{}());

  if (visualize_) {
    viz_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      name_ + "/trajectories", 1);
    optimal_path_pub_ = node->create_publisher<nav_msgs::msg::Path>(
      name_ + "/optimal_path", 1);
  }

  RCLCPP_INFO(
    logger_,
    "swerve_mppi_controller configured: MPPI-H %d samples x %d steps @ dt=%.3f, "
    "sampling=%s, steer_max=%.2frad rate=%.1frad/s, mode_switch=%s, frame=%s",
    batch_size_, time_steps_, model_dt_, use_nln_ ? "NLN(log-MPPI)" : "Gaussian",
    steering_angle_max_, steering_rate_max_, mode_switching_enabled_ ? "on" : "off",
    global_frame_.c_str());
}

void SwerveMPPIController::cleanup()
{
  viz_pub_.reset();
  optimal_path_pub_.reset();
  RCLCPP_INFO(logger_, "Cleaning up swerve_mppi_controller %s", name_.c_str());
}

void SwerveMPPIController::activate()
{
  if (viz_pub_) {viz_pub_->on_activate();}
  if (optimal_path_pub_) {optimal_path_pub_->on_activate();}
  std::fill(control_sequence_.begin(), control_sequence_.end(), Control{});
  have_last_cmd_ = false;
  RCLCPP_INFO(logger_, "Activating swerve_mppi_controller %s", name_.c_str());
}

void SwerveMPPIController::deactivate()
{
  if (viz_pub_) {viz_pub_->on_deactivate();}
  if (optimal_path_pub_) {optimal_path_pub_->on_deactivate();}
  RCLCPP_INFO(logger_, "Deactivating swerve_mppi_controller %s", name_.c_str());
}

void SwerveMPPIController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
  have_last_cmd_ = false;
}

void SwerveMPPIController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit <= 0.0) {
    speed_limit_ratio_ = 1.0f;
  } else if (percentage) {
    speed_limit_ratio_ = clampf(static_cast<float>(speed_limit) / 100.0f, 0.0f, 1.0f);
  } else {
    speed_limit_ratio_ =
      clampf(static_cast<float>(speed_limit) / std::max(vx_max_, 1e-3f), 0.0f, 1.0f);
  }
}

unsigned char SwerveMPPIController::costAtWorld(double wx, double wy) const
{
  unsigned int mx = 0, my = 0;
  if (!costmap_->worldToMap(wx, wy, mx, my)) {
    return consider_unknown_as_obstacle_ ?
           nav2_costmap_2d::LETHAL_OBSTACLE : nav2_costmap_2d::FREE_SPACE;
  }
  return costmap_->getCost(mx, my);
}

// ---------------------------------------------------------------------------
// 4WIDS kinematics
// ---------------------------------------------------------------------------

SwerveMPPIController::StepOut SwerveMPPIController::swerveStep(
  State & s, float vx_c, float vy_c, float wz_c, float dt) const
{
  StepOut out;
  std::array<float, 4> rax{{0, 0, 0, 0}}, ray{{0, 0, 0, 0}};
  float steer_cost = 0.0f, sat_cost = 0.0f, realign_cost = 0.0f;
  const float spd_lim = wheel_speed_max_ * wheel_radius_;

  for (int i = 0; i < 4; ++i) {
    const float xi = module_x_[i], yi = module_y_[i];
    // Desired module ground velocity (inverse kinematics).
    const float ax = vx_c - wz_c * yi;
    const float ay = vy_c + wz_c * xi;
    float theta_target = std::atan2(ay, ax);
    float spd = std::hypot(ax, ay);

    // Steering-flip: reach the same line via angle+pi with reversed wheel spin,
    // choosing whichever branch is closer to the current module angle.
    if (enable_steering_flip_) {
      const float flipped = normalizeAngle(theta_target + static_cast<float>(M_PI));
      const float d_direct = std::fabs(normalizeAngle(theta_target - s.steer[i]));
      const float d_flip = std::fabs(normalizeAngle(flipped - s.steer[i]));
      if (d_flip < d_direct) {
        theta_target = flipped;
        spd = -spd;
      }
    }

    // Feasibility costs measured against the demanded target (pre-limit).
    sat_cost += std::max(0.0f, std::fabs(theta_target) - steering_angle_max_);
    const float jump = std::fabs(normalizeAngle(theta_target - s.steer[i]));
    realign_cost += std::max(0.0f, jump - steering_realign_threshold_);

    // Rate + angle limit: the module angle is rollout state.
    float dth = normalizeAngle(theta_target - s.steer[i]);
    const float max_step = steering_rate_max_ * dt;
    dth = clampf(dth, -max_step, max_step);
    const float new_angle =
      clampf(s.steer[i] + dth, -steering_angle_max_, steering_angle_max_);
    steer_cost += std::fabs(new_angle - s.steer[i]);
    s.steer[i] = new_angle;

    // Realized wheel velocity follows the angle actually reached.
    spd = clampf(spd, -spd_lim, spd_lim);
    rax[i] = spd * std::cos(new_angle);
    ray[i] = spd * std::sin(new_angle);
  }

  // Realized body twist by closed-form least-squares forward kinematics
  // (symmetric module layout => sum(x)=sum(y)=0).
  float rvx = 0.0f, rvy = 0.0f;
  for (int i = 0; i < 4; ++i) {rvx += rax[i]; rvy += ray[i];}
  rvx *= 0.25f;
  rvy *= 0.25f;
  float num = 0.0f, den = 0.0f;
  for (int i = 0; i < 4; ++i) {
    num += (ray[i] - rvy) * module_x_[i] - (rax[i] - rvx) * module_y_[i];
    den += module_x_[i] * module_x_[i] + module_y_[i] * module_y_[i];
  }
  const float rwz = den > 1e-9f ? num / den : 0.0f;

  // Integrate the pose with the realized twist.
  const float cy = std::cos(s.yaw), sy = std::sin(s.yaw);
  s.x += (rvx * cy - rvy * sy) * dt;
  s.y += (rvx * sy + rvy * cy) * dt;
  s.yaw = normalizeAngle(s.yaw + rwz * dt);

  out.rvx = rvx;
  out.rvy = rvy;
  out.rwz = rwz;
  out.steer_cost = steering_smoothness_weight_ * steer_cost;
  out.sat_cost = steering_saturation_weight_ * sat_cost;
  out.realign_cost = steering_realign_weight_ * realign_cost;
  return out;
}

void SwerveMPPIController::seedSteerFromTwist(State & s, float vx, float vy, float wz) const
{
  for (int i = 0; i < 4; ++i) {
    const float ax = vx - wz * module_y_[i];
    const float ay = vy + wz * module_x_[i];
    s.steer[i] = clampf(std::atan2(ay, ax), -steering_angle_max_, steering_angle_max_);
  }
}

void SwerveMPPIController::twistToControl4D(const Control & u, std::array<float, 4> & c) const
{
  // Diagonal FL (index 0), RR (index 3).
  const float ax_fl = u.vx - u.wz * module_y_[0];
  const float ay_fl = u.vy + u.wz * module_x_[0];
  const float ax_rr = u.vx - u.wz * module_y_[3];
  const float ay_rr = u.vy + u.wz * module_x_[3];
  c[0] = std::atan2(ay_fl, ax_fl);   // fl_steer
  c[1] = std::atan2(ay_rr, ax_rr);   // rr_steer
  c[2] = std::hypot(ax_fl, ay_fl);   // fl_vel [m/s]
  c[3] = std::hypot(ax_rr, ay_rr);   // rr_vel [m/s]
}

Control SwerveMPPIController::control4DToTwist(const std::array<float, 4> & c) const
{
  const float fls = c[0], rrs = c[1], flv = c[2], rrv = c[3];
  const float A = flv * std::cos(fls), B = flv * std::sin(fls);
  const float C = rrv * std::cos(rrs), D = rrv * std::sin(rrs);
  Control u;
  u.vx = 0.5f * (A + C);
  u.vy = 0.5f * (B + D);
  const float d_l = module_y_[0];          // +half-track (left)
  const float d_r = -module_y_[3];         // +half-track (right)
  const float w_l = (A - u.vx) / (-std::max(d_l, 1e-3f));
  const float w_r = (C - u.vx) / std::max(d_r, 1e-3f);
  u.wz = 0.5f * (w_l + w_r);
  return u;
}

nav_msgs::msg::Path SwerveMPPIController::transformGlobalPlan(
  const geometry_msgs::msg::PoseStamped & pose)
{
  nav_msgs::msg::Path out;
  out.header.frame_id = global_frame_;
  out.header.stamp = pose.header.stamp;

  if (global_plan_.poses.empty()) {
    throw nav2_core::PlannerException("Received an empty global plan");
  }

  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform(
      global_frame_, global_plan_.header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    throw nav2_core::PlannerException(
            std::string("Could not transform global plan to ") + global_frame_ +
            ": " + ex.what());
  }

  std::vector<geometry_msgs::msg::PoseStamped> transformed;
  transformed.reserve(global_plan_.poses.size());
  for (const auto & p : global_plan_.poses) {
    geometry_msgs::msg::PoseStamped tp;
    tf2::doTransform(p, tp, tf);
    tp.header.frame_id = global_frame_;
    transformed.push_back(tp);
  }

  size_t nearest = 0;
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i < transformed.size(); ++i) {
    const double dx = transformed[i].pose.position.x - pose.pose.position.x;
    const double dy = transformed[i].pose.position.y - pose.pose.position.y;
    const double d = dx * dx + dy * dy;
    if (d < best) {
      best = d;
      nearest = i;
    }
  }

  plan_x_.clear();
  plan_y_.clear();
  double accumulated = 0.0;
  for (size_t i = nearest; i < transformed.size(); ++i) {
    if (i > nearest) {
      const double dx = transformed[i].pose.position.x - transformed[i - 1].pose.position.x;
      const double dy = transformed[i].pose.position.y - transformed[i - 1].pose.position.y;
      accumulated += std::hypot(dx, dy);
    }
    out.poses.push_back(transformed[i]);
    plan_x_.push_back(static_cast<float>(transformed[i].pose.position.x));
    plan_y_.push_back(static_cast<float>(transformed[i].pose.position.y));
    if (accumulated > prune_distance_) {
      break;
    }
  }

  const auto & last = transformed.back();
  goal_x_ = static_cast<float>(last.pose.position.x);
  goal_y_ = static_cast<float>(last.pose.position.y);
  goal_yaw_ = static_cast<float>(tf2::getYaw(last.pose.orientation));

  return out;
}

void SwerveMPPIController::trackingError(
  const State & x0, float & dist_err, float & yaw_err) const
{
  dist_err = 0.0f;
  yaw_err = 0.0f;
  if (plan_x_.empty()) {return;}

  size_t nearest = 0;
  float best = std::numeric_limits<float>::max();
  for (size_t i = 0; i < plan_x_.size(); ++i) {
    const float dx = x0.x - plan_x_[i], dy = x0.y - plan_y_[i];
    const float d = dx * dx + dy * dy;
    if (d < best) {best = d; nearest = i;}
  }
  dist_err = std::sqrt(best);

  // Path heading from the nearest segment.
  const size_t j = (nearest + 1 < plan_x_.size()) ? nearest + 1 : nearest;
  const size_t k = (nearest + 1 < plan_x_.size()) ? nearest : (nearest > 0 ? nearest - 1 : nearest);
  const float path_heading = std::atan2(plan_y_[j] - plan_y_[k], plan_x_[j] - plan_x_[k]);
  yaw_err = normalizeAngle(x0.yaw - path_heading);
}

unsigned char SwerveMPPIController::nominalProximity(const State & x0) const
{
  State s = x0;
  unsigned char worst = nav2_costmap_2d::FREE_SPACE;
  for (int t = 0; t < time_steps_; ++t) {
    swerveStep(s, control_sequence_[t].vx, control_sequence_[t].vy,
      control_sequence_[t].wz, model_dt_);
    const unsigned char c = costAtWorld(s.x, s.y);
    if (c != nav2_costmap_2d::NO_INFORMATION && c > worst) {worst = c;}
  }
  return worst;
}

// ---------------------------------------------------------------------------
// MPPI optimization (3D or 4D sampling; shared rollout / cost / weighting)
// ---------------------------------------------------------------------------

void SwerveMPPIController::optimize(const State & x0, const Control & u_prev, Mode mode)
{
  const int T = time_steps_;
  const int K = batch_size_;
  const float dt = model_dt_;

  const float vx_hi = vx_max_ * speed_limit_ratio_;
  const float vx_lo = vx_min_ * speed_limit_ratio_;
  const float vy_hi = vy_max_ * speed_limit_ratio_;
  const float wz_hi = wz_max_;
  const float spd_lim = wheel_speed_max_ * wheel_radius_;

  // Adaptive sampling: shrink lateral sampling near obstacles.
  float vy_std_eff = vy_std_;
  if (adaptive_sampling_) {
    const unsigned char prox = nominalProximity(x0);
    if (prox >= risk_cost_threshold_) {vy_std_eff *= safety_vy_scale_;}
  }

  const float ln_mu = -0.5f * ln_sigma_ * ln_sigma_;
  auto sampleNoise = [&](float sig) -> float {
      const float z = norm_(rng_);
      if (!use_nln_) {return sig * z;}
      const float ln = std::exp(ln_sigma_ * norm_(rng_) + ln_mu);
      return sig * z * ln;
    };

  const float d0 = std::hypot(x0.x - goal_x_, x0.y - goal_y_);
  const bool near_goal = d0 < goal_reach_threshold_;

  // Heading target = furthest look-ahead point on the pruned plan. When the
  // robot is badly misaligned (goal behind / overshot) we drop the forward and
  // twirl penalties so it can reverse or arc around instead of driving on --
  // this robot cannot rotate in place (steering is limited to ~+/-55deg).
  const float tgt_x = plan_x_.empty() ? goal_x_ : plan_x_.back();
  const float tgt_y = plan_y_.empty() ? goal_y_ : plan_y_.back();
  const float head_err0 =
    std::fabs(normalizeAngle(std::atan2(tgt_y - x0.y, tgt_x - x0.x) - x0.yaw));
  const bool misaligned = head_err0 > heading_align_threshold_;

  const float fwd_w = (near_goal || misaligned) ? 0.0f : prefer_forward_weight_;
  const float twirl_w = (near_goal || misaligned) ? 0.0f : twirling_weight_;
  const float prog_w = near_goal ? 0.0f : progress_weight_;
  const float vx_hi_run = near_goal ? std::min(vx_hi, goal_approach_speed_) : vx_hi;
  const float vx_lo_run = near_goal ? std::max(vx_lo, -goal_approach_speed_) : vx_lo;

  // The 4D core samples per-wheel angles/speeds around a nominal seeded from the
  // shared warm-start twist (this realizes the MPPI-H warm-start exchange).
  if (mode == Mode::FOUR_D) {
    for (int t = 0; t < T; ++t) {twistToControl4D(control_sequence_[t], control4d_[t]);}
  }

  for (int iter = 0; iter < iteration_count_; ++iter) {
    for (int k = 0; k < K; ++k) {
      State s = x0;
      const int base = k * T;
      float traj_cost = 0.0f;
      float survival = 1.0f;
      float d_prev = d0;
      float pvx = u_prev.vx, pvy = u_prev.vy, pwz = u_prev.wz;

      for (int t = 0; t < T; ++t) {
        // Produce the commanded body twist for this step from the sample.
        float dvx_c, dvy_c, dwz_c;
        if (mode == Mode::THREE_D) {
          dvx_c = clampf(control_sequence_[t].vx + sampleNoise(vx_std_), vx_lo_run, vx_hi_run);
          dvy_c = clampf(control_sequence_[t].vy + sampleNoise(vy_std_eff), -vy_hi, vy_hi);
          dwz_c = clampf(control_sequence_[t].wz + sampleNoise(wz_std_), -wz_hi, wz_hi);
          noise_vx_[base + t] = dvx_c - control_sequence_[t].vx;
          noise_vy_[base + t] = dvy_c - control_sequence_[t].vy;
          noise_wz_[base + t] = dwz_c - control_sequence_[t].wz;
        } else {
          const float fls =
            clampf(control4d_[t][0] + sampleNoise(steer_std_), -steering_angle_max_, steering_angle_max_);
          const float rrs =
            clampf(control4d_[t][1] + sampleNoise(steer_std_), -steering_angle_max_, steering_angle_max_);
          const float flv = clampf(control4d_[t][2] + sampleNoise(drive_vel_std_), -spd_lim, spd_lim);
          const float rrv = clampf(control4d_[t][3] + sampleNoise(drive_vel_std_), -spd_lim, spd_lim);
          noise_fls_[base + t] = fls - control4d_[t][0];
          noise_rrs_[base + t] = rrs - control4d_[t][1];
          noise_flv_[base + t] = flv - control4d_[t][2];
          noise_rrv_[base + t] = rrv - control4d_[t][3];
          const Control tw = control4DToTwist({{fls, rrs, flv, rrv}});
          dvx_c = clampf(tw.vx, vx_lo_run, vx_hi_run);
          dvy_c = clampf(tw.vy, -vy_hi, vy_hi);
          dwz_c = clampf(tw.wz, -wz_hi, wz_hi);
        }

        // Shared physically-correct 4WIDS step -> realized twist.
        const StepOut st = swerveStep(s, dvx_c, dvy_c, dwz_c, dt);
        traj_cost += st.steer_cost + st.sat_cost + st.realign_cost;

        // Path alignment (nearest pruned plan point).
        float nearest = std::numeric_limits<float>::max();
        for (size_t i = 0; i < plan_x_.size(); ++i) {
          const float dx = s.x - plan_x_[i];
          const float dy = s.y - plan_y_[i];
          const float d = dx * dx + dy * dy;
          if (d < nearest) {nearest = d;}
        }
        traj_cost += path_align_weight_ * nearest;

        // Risk from costmap.
        const unsigned char c = costAtWorld(s.x, s.y);
        float p_col = 0.0f;
        if (c == nav2_costmap_2d::LETHAL_OBSTACLE ||
          c == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        {
          p_col = 1.0f;
        } else if (c == nav2_costmap_2d::NO_INFORMATION) {
          p_col = consider_unknown_as_obstacle_ ? 1.0f : 0.0f;
        } else if (static_cast<float>(c) > risk_cost_threshold_) {
          p_col = (static_cast<float>(c) - risk_cost_threshold_) /
            (253.0f - risk_cost_threshold_);
        }
        survival *= (1.0f - p_col);
        traj_cost += obstacle_weight_ * (static_cast<float>(c) / 253.0f);

        // Prefer forward, suppress crab (on realized motion).
        if (st.rvx < 0.0f) {traj_cost += fwd_w * (-st.rvx);}
        traj_cost += crab_weight_ * std::fabs(st.rvy);

        const float d_cur = std::hypot(s.x - goal_x_, s.y - goal_y_);
        if (d_cur > goal_angle_threshold_) {
          traj_cost += twirl_w * std::fabs(st.rwz);
        }
        // Heading alignment toward the look-ahead target (drives the turn-around
        // arc; disabled near the goal where goal-yaw alignment takes over).
        if (!near_goal) {
          const float bearing = std::atan2(tgt_y - s.y, tgt_x - s.x);
          traj_cost += heading_weight_ * std::fabs(normalizeAngle(bearing - s.yaw));
        }
        if (near_goal) {
          traj_cost += goal_weight_ * d_cur;
          if (d_cur < goal_angle_threshold_) {
            traj_cost += goal_angle_weight_ * std::fabs(normalizeAngle(s.yaw - goal_yaw_));
          }
        }

        // Progress reward + smoothness / action (on realized twist).
        traj_cost -= prog_w * std::max(0.0f, d_prev - d_cur);
        d_prev = d_cur;
        const float dvx = st.rvx - pvx, dvy = st.rvy - pvy, dwz = st.rwz - pwz;
        traj_cost += du_weight_ * (dvx * dvx + dvy * dvy + dwz * dwz);
        traj_cost += action_weight_ * (st.rvx * st.rvx + st.rvy * st.rvy + st.rwz * st.rwz);
        pvx = st.rvx; pvy = st.rvy; pwz = st.rwz;

        if (t == T - 1) {
          traj_cost += goal_weight_ * d_cur;
          if (d_cur < goal_angle_threshold_) {
            traj_cost += goal_angle_weight_ * std::fabs(normalizeAngle(s.yaw - goal_yaw_));
          }
        }
      }

      const float cp = 1.0f - survival;
      traj_cost += risk_weight_ * cp;
      if (cp > cp_threshold_) {traj_cost += collision_cost_;}
      costs_[k] = traj_cost;
    }

    // Path-integral weights.
    float beta = std::numeric_limits<float>::max();
    for (int k = 0; k < K; ++k) {beta = std::min(beta, costs_[k]);}
    const float inv_lambda = 1.0f / std::max(temperature_, 1e-6f);
    float eta = 0.0f;
    for (int k = 0; k < K; ++k) {
      costs_[k] = std::exp(-inv_lambda * (costs_[k] - beta));
      eta += costs_[k];
    }
    const float inv_eta = 1.0f / std::max(eta, 1e-9f);

    // Weighted update of the active nominal.
    for (int t = 0; t < T; ++t) {
      if (mode == Mode::THREE_D) {
        float dvx = 0.0f, dvy = 0.0f, dwz = 0.0f;
        for (int k = 0; k < K; ++k) {
          const float w = costs_[k] * inv_eta;
          const int idx = k * T + t;
          dvx += w * noise_vx_[idx];
          dvy += w * noise_vy_[idx];
          dwz += w * noise_wz_[idx];
        }
        control_sequence_[t].vx = clampf(control_sequence_[t].vx + dvx, vx_lo_run, vx_hi_run);
        control_sequence_[t].vy = clampf(control_sequence_[t].vy + dvy, -vy_hi, vy_hi);
        control_sequence_[t].wz = clampf(control_sequence_[t].wz + dwz, -wz_hi, wz_hi);
      } else {
        float dfls = 0.0f, drrs = 0.0f, dflv = 0.0f, drrv = 0.0f;
        for (int k = 0; k < K; ++k) {
          const float w = costs_[k] * inv_eta;
          const int idx = k * T + t;
          dfls += w * noise_fls_[idx];
          drrs += w * noise_rrs_[idx];
          dflv += w * noise_flv_[idx];
          drrv += w * noise_rrv_[idx];
        }
        control4d_[t][0] =
          clampf(control4d_[t][0] + dfls, -steering_angle_max_, steering_angle_max_);
        control4d_[t][1] =
          clampf(control4d_[t][1] + drrs, -steering_angle_max_, steering_angle_max_);
        control4d_[t][2] = clampf(control4d_[t][2] + dflv, -spd_lim, spd_lim);
        control4d_[t][3] = clampf(control4d_[t][3] + drrv, -spd_lim, spd_lim);
      }
    }
  }

  // Fold the 4D result back into the shared warm-start twist sequence.
  if (mode == Mode::FOUR_D) {
    for (int t = 0; t < T; ++t) {control_sequence_[t] = control4DToTwist(control4d_[t]);}
  }
}

void SwerveMPPIController::shiftControlSequence()
{
  for (int t = 0; t + 1 < time_steps_; ++t) {
    control_sequence_[t] = control_sequence_[t + 1];
  }
}

geometry_msgs::msg::TwistStamped SwerveMPPIController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  costmap_ = costmap_ros_->getCostmap();
  transformGlobalPlan(pose);

  State x0;
  x0.x = static_cast<float>(pose.pose.position.x);
  x0.y = static_cast<float>(pose.pose.position.y);
  x0.yaw = static_cast<float>(tf2::getYaw(pose.pose.orientation));
  // Seed module angles from the measured twist for rate-limit continuity.
  seedSteerFromTwist(x0, static_cast<float>(velocity.linear.x),
    static_cast<float>(velocity.linear.y), static_cast<float>(velocity.angular.z));

  Control u_prev;
  u_prev.vx = static_cast<float>(velocity.linear.x);
  u_prev.vy = static_cast<float>(velocity.linear.y);
  u_prev.wz = static_cast<float>(velocity.angular.z);

  // MPPI-H mode selection from tracking error.
  float dist_err = 0.0f, yaw_err = 0.0f;
  trackingError(x0, dist_err, yaw_err);
  const Mode mode =
    (mode_switching_enabled_ &&
    (dist_err > dist_error_threshold_ || std::fabs(yaw_err) > yaw_error_threshold_)) ?
    Mode::FOUR_D : Mode::THREE_D;
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000, "swerve_mppi_controller mode=%s (dist_err=%.2f yaw_err=%.2f)",
    mode == Mode::FOUR_D ? "4D" : "3D", dist_err, yaw_err);

  optimize(x0, u_prev, mode);

  if (visualize_) {publishVisualization(x0);}

  if (!have_last_cmd_) {
    last_cmd_ = u_prev;
    have_last_cmd_ = true;
  }
  const Control out = smoothCommand(control_sequence_.front());
  last_cmd_ = out;

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = pose.header.frame_id;
  cmd.header.stamp = clock_->now();
  cmd.twist.linear.x = out.vx;
  cmd.twist.linear.y = out.vy;
  cmd.twist.angular.z = out.wz;

  shiftControlSequence();
  return cmd;
}

Control SwerveMPPIController::smoothCommand(const Control & raw)
{
  const float dvx_max = vx_acc_lim_ * control_period_;
  const float dvy_max = vy_acc_lim_ * control_period_;
  const float dwz_max = wz_acc_lim_ * control_period_;
  Control lim;
  lim.vx = last_cmd_.vx + clampf(raw.vx - last_cmd_.vx, -dvx_max, dvx_max);
  lim.vy = last_cmd_.vy + clampf(raw.vy - last_cmd_.vy, -dvy_max, dvy_max);
  lim.wz = last_cmd_.wz + clampf(raw.wz - last_cmd_.wz, -dwz_max, dwz_max);

  const float a = clampf(command_smoothing_, 0.0f, 1.0f);
  Control out;
  out.vx = last_cmd_.vx + a * (lim.vx - last_cmd_.vx);
  out.vy = last_cmd_.vy + a * (lim.vy - last_cmd_.vy);
  out.wz = last_cmd_.wz + a * (lim.wz - last_cmd_.wz);
  return out;
}

void SwerveMPPIController::publishVisualization(const State & x0)
{
  const auto stamp = clock_->now();

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = stamp;

  visualization_msgs::msg::MarkerArray markers;

  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = global_frame_;
  clear.header.stamp = stamp;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear);

  visualization_msgs::msg::Marker opt;
  opt.header.frame_id = global_frame_;
  opt.header.stamp = stamp;
  opt.ns = "optimal";
  opt.id = 0;
  opt.type = visualization_msgs::msg::Marker::LINE_STRIP;
  opt.action = visualization_msgs::msg::Marker::ADD;
  opt.scale.x = 0.04;
  opt.color.g = 1.0f;
  opt.color.a = 1.0f;
  opt.pose.orientation.w = 1.0;

  State s = x0;
  for (int t = 0; t < time_steps_; ++t) {
    swerveStep(s, control_sequence_[t].vx, control_sequence_[t].vy,
      control_sequence_[t].wz, model_dt_);
    geometry_msgs::msg::Point pt;
    pt.x = s.x;
    pt.y = s.y;
    opt.points.push_back(pt);

    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position = pt;
    ps.pose.orientation.z = std::sin(s.yaw * 0.5f);
    ps.pose.orientation.w = std::cos(s.yaw * 0.5f);
    path.poses.push_back(ps);
  }
  markers.markers.push_back(opt);

  // Candidate rollouts (thin grey) pushed through the same feasible model.
  for (int cidx = 0; cidx < viz_trajectories_; ++cidx) {
    visualization_msgs::msg::Marker cand;
    cand.header.frame_id = global_frame_;
    cand.header.stamp = stamp;
    cand.ns = "candidates";
    cand.id = cidx + 1;
    cand.type = visualization_msgs::msg::Marker::LINE_STRIP;
    cand.action = visualization_msgs::msg::Marker::ADD;
    cand.scale.x = 0.01;
    cand.color.r = 0.6f;
    cand.color.g = 0.6f;
    cand.color.b = 0.6f;
    cand.color.a = 0.35f;
    cand.pose.orientation.w = 1.0;

    State cs = x0;
    for (int t = 0; t < time_steps_; ++t) {
      const float vx = clampf(control_sequence_[t].vx + vx_std_ * norm_(rng_), vx_min_, vx_max_);
      const float vy = clampf(control_sequence_[t].vy + vy_std_ * norm_(rng_), -vy_max_, vy_max_);
      const float wz = clampf(control_sequence_[t].wz + wz_std_ * norm_(rng_), -wz_max_, wz_max_);
      swerveStep(cs, vx, vy, wz, model_dt_);
      geometry_msgs::msg::Point pt;
      pt.x = cs.x;
      pt.y = cs.y;
      cand.points.push_back(pt);
    }
    markers.markers.push_back(cand);
  }

  viz_pub_->publish(markers);
  optimal_path_pub_->publish(path);
}

}  // namespace swerve_mppi_controller

PLUGINLIB_EXPORT_CLASS(swerve_mppi_controller::SwerveMPPIController, nav2_core::Controller)
