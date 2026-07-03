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
//
// A self-contained (no nav2_mppi_controller) MPPI controller for 4WIDS
// swerve-drive robots, following the MizuhoAOKI mppi_swerve_drive_ros MPPI-H
// scheme (IROS 2024) plus log-MPPI / DRA-MPPI / PA-MPPI ideas:
//
//   * Physically-correct 4WIDS model: 4 per-wheel steering angles are rollout
//     state, rate/angle limited (±0.959 rad, 5 rad/s); the realized body twist
//     is recovered by forward kinematics from the angles actually reached, so
//     infeasible "instant radius" demands produce degraded, penalized motion.
//   * MPPI-H switching: a 3D core samples body twist (vx,vy,wz); a 4D core
//     samples per-wheel steering angles + drive speeds (feasible by
//     construction). The mode is selected each cycle from tracking error; the
//     nominal twist sequence is the shared warm-start.
//   * log-MPPI NLN sampling, DRA-MPPI risk cost, PA-MPPI ||du||^2 + progress.

#ifndef SWERVE_MPPI_CONTROLLER__SWERVE_MPPI_CONTROLLER_HPP_
#define SWERVE_MPPI_CONTROLLER__SWERVE_MPPI_CONTROLLER_HPP_

#include <array>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace swerve_mppi_controller
{

/// A single body-twist control (also the plugin's output).
struct Control
{
  float vx {0.0f};
  float vy {0.0f};
  float wz {0.0f};
};

/// Planar rollout state including the 4 per-wheel steering angles [FL,FR,RL,RR].
struct State
{
  float x {0.0f};
  float y {0.0f};
  float yaw {0.0f};
  std::array<float, 4> steer {{0.0f, 0.0f, 0.0f, 0.0f}};
};

/**
 * @class SwerveMPPIController
 * @brief 4WIDS MPPI-H controller plugin (self-contained; only nav2_core +
 *        nav2_costmap_2d, never nav2_mppi_controller).
 */
class SwerveMPPIController : public nav2_core::Controller
{
public:
  SwerveMPPIController() = default;
  ~SwerveMPPIController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

protected:
  /// MPPI-H sampling space for a given cycle.
  enum class Mode { THREE_D, FOUR_D };

  /// Output of one shared 4WIDS kinematic step (realized twist + steering cost).
  struct StepOut
  {
    float rvx {0.0f};
    float rvy {0.0f};
    float rwz {0.0f};
    float steer_cost {0.0f};
    float sat_cost {0.0f};
    float realign_cost {0.0f};
  };

  template<typename T>
  T declareOrGet(const std::string & suffix, const T & default_value);

  nav_msgs::msg::Path transformGlobalPlan(const geometry_msgs::msg::PoseStamped & pose);

  /// Shared 4WIDS kinematic step: drive the 4 module angles (rollout state)
  /// under rate/angle limits toward the commanded twist and return the realized
  /// twist (from the angles actually reached) plus steering feasibility costs.
  StepOut swerveStep(State & s, float vx_c, float vy_c, float wz_c, float dt) const;

  /// Seed the 4 module angles from a measured body twist (per-module IK).
  void seedSteerFromTwist(State & s, float vx, float vy, float wz) const;

  /// Diagonal (FL,RR) inverse kinematics: twist -> (fl_steer,rr_steer,fl_vel,rr_vel).
  void twistToControl4D(const Control & u, std::array<float, 4> & c) const;

  /// Diagonal (FL,RR) forward kinematics: (fl_steer,rr_steer,fl_vel,rr_vel) -> twist.
  Control control4DToTwist(const std::array<float, 4> & c) const;

  /// Run one MPPI optimization in the given sampling space; mutates the shared
  /// nominal twist sequence control_sequence_.
  void optimize(const State & x0, const Control & u_prev, Mode mode);

  /// Tracking error of the robot vs the pruned plan (for MPPI-H mode selection).
  void trackingError(const State & x0, float & dist_err, float & yaw_err) const;

  /// Max costmap cost along the current nominal rollout (adaptive sampling probe).
  unsigned char nominalProximity(const State & x0) const;

  unsigned char costAtWorld(double wx, double wy) const;

  void shiftControlSequence();

  /// Acceleration-limit + low-pass filter the emitted command for smoothness.
  Control smoothCommand(const Control & raw);

  void publishVisualization(const State & x0);

  // --- ROS handles ---
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_ {nullptr};
  rclcpp::Logger logger_ {rclcpp::get_logger("SwerveMPPIController")};
  rclcpp::Clock::SharedPtr clock_;
  std::string name_;
  std::string global_frame_;

  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<
      visualization_msgs::msg::MarkerArray>> viz_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<
      nav_msgs::msg::Path>> optimal_path_pub_;

  nav_msgs::msg::Path global_plan_;

  // --- Core MPPI hyper-parameters ---
  int time_steps_ {40};
  int batch_size_ {2000};
  int iteration_count_ {1};
  float model_dt_ {0.05f};
  float temperature_ {0.2f};

  // Body-twist limits.
  float vx_max_ {1.0f};
  float vx_min_ {-0.5f};
  float vy_max_ {0.1f};
  float wz_max_ {1.5f};

  // 3D-core sampling std devs.
  float vx_std_ {0.5f};
  float vy_std_ {0.05f};
  float wz_std_ {0.5f};

  // --- log-MPPI NLN sampling ---
  bool use_nln_ {true};
  float ln_sigma_ {0.6f};

  // --- adaptive (switching) sampling: shrink vy near obstacles ---
  bool adaptive_sampling_ {true};
  float safety_vy_scale_ {0.25f};

  // --- 4WIDS geometry & steering limits ---
  std::array<float, 4> module_x_ {{0.265f, 0.265f, -0.265f, -0.265f}};   // [FL,FR,RL,RR]
  std::array<float, 4> module_y_ {{0.256f, -0.256f, 0.256f, -0.256f}};
  float wheel_radius_ {0.103f};
  float steering_angle_max_ {0.959f};     // ±54.9 deg
  float steering_rate_max_ {5.0f};        // [rad/s]
  float wheel_speed_max_ {50.0f};         // [rad/s]
  float steering_realign_threshold_ {1.0f};
  float steering_smoothness_weight_ {1.0f};
  float steering_saturation_weight_ {8.0f};
  float steering_realign_weight_ {15.0f};
  bool enable_steering_flip_ {true};

  // --- MPPI-H mode switching ---
  bool mode_switching_enabled_ {true};
  float dist_error_threshold_ {0.5f};
  float yaw_error_threshold_ {0.5f};
  // 4D-core sampling std devs (fl_steer, rr_steer [rad]; fl_vel, rr_vel [m/s]).
  float steer_std_ {0.3f};
  float drive_vel_std_ {0.3f};

  // --- DRA-MPPI risk-aware costs ---
  float risk_weight_ {20.0f};
  float cp_threshold_ {0.9f};
  float risk_cost_threshold_ {200.0f};   // only near-inscribed cells count as risk
  float collision_cost_ {1000.0f};

  // --- PA-MPPI smoothness / progress ---
  float du_weight_ {0.5f};
  float action_weight_ {0.0f};
  float progress_weight_ {5.0f};

  // --- classic critics ---
  float goal_weight_ {5.0f};
  float goal_angle_weight_ {3.0f};
  float goal_angle_threshold_ {0.5f};
  float goal_reach_threshold_ {1.2f};
  float goal_approach_speed_ {0.3f};
  float path_align_weight_ {2.0f};
  float obstacle_weight_ {2.0f};
  float prefer_forward_weight_ {15.0f};
  float crab_weight_ {10.0f};
  float twirling_weight_ {2.0f};
  // heading alignment toward the look-ahead path point (enables turn-around when
  // the goal is behind; ±55deg steering makes in-place rotation infeasible).
  float heading_weight_ {3.0f};
  float heading_align_threshold_ {1.0f};   // [rad] beyond this, allow reverse/arc

  float prune_distance_ {1.7f};
  double transform_tolerance_ {0.1};
  bool consider_unknown_as_obstacle_ {false};

  // --- output smoothing (anti-jerk) ---
  float control_period_ {0.05f};
  float vx_acc_lim_ {2.5f};
  float vy_acc_lim_ {2.5f};
  float wz_acc_lim_ {3.2f};
  float command_smoothing_ {0.6f};
  Control last_cmd_ {};
  bool have_last_cmd_ {false};

  // --- visualization ---
  bool visualize_ {false};
  int viz_trajectories_ {30};

  float speed_limit_ratio_ {1.0f};

  // --- optimizer working buffers ---
  std::vector<Control> control_sequence_;                 // shared nominal twist (warm-start)
  std::vector<std::array<float, 4>> control4d_;           // 4D-core nominal (fls,rrs,flv,rrv)
  std::vector<float> noise_vx_;                           // 3D noise, size batch_size_*time_steps_
  std::vector<float> noise_vy_;
  std::vector<float> noise_wz_;
  std::vector<float> noise_fls_;                          // 4D noise
  std::vector<float> noise_rrs_;
  std::vector<float> noise_flv_;
  std::vector<float> noise_rrv_;
  std::vector<float> costs_;                              // size batch_size_

  std::vector<float> plan_x_;
  std::vector<float> plan_y_;
  float goal_x_ {0.0f};
  float goal_y_ {0.0f};
  float goal_yaw_ {0.0f};

  std::mt19937 rng_;
  std::normal_distribution<float> norm_ {0.0f, 1.0f};
};

}  // namespace swerve_mppi_controller

#endif  // SWERVE_MPPI_CONTROLLER__SWERVE_MPPI_CONTROLLER_HPP_
