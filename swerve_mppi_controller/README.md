# swerve_mppi_controller

A **self-contained MPPI-H controller plugin** for Nav2, targeting **4-wheel
independent drive & steer (4WIDS) swerve** robots. The optimizer is written from
scratch and does **not** depend on `nav2_mppi_controller`. The only Nav2 packages
it uses are the ones any controller plugin must:

| Dependency | Why |
|------------|-----|
| `nav2_core` | `Controller` / `GoalChecker` interfaces the plugin implements |
| `nav2_costmap_2d` | reads the local costmap for obstacle / collision cost |

- **Plugin class:** `swerve_mppi_controller::SwerveMPPIController`
- **C++ namespace:** `swerve_mppi_controller`
- **Output:** always a body `geometry_msgs/Twist` (`vx`, `vy`, `wz`)

The controller fuses a physically-correct 4WIDS motion model with the **MPPI-H**
switching scheme from MizuhoAOKI's `mppi_swerve_drive_ros` (IROS 2024), plus
ideas from log-MPPI, DRA-MPPI, and PA-MPPI.

## 1. Physically-correct 4WIDS motion model

Unlike a naive holonomic model that assumes any body twist is instantly
realizable, this controller treats the **4 per-wheel steering angles**
`[FL, FR, RL, RR]` as **rollout state** (`State::steer`). Each rollout step
(`swerveStep`) does the following per module:

1. **Inverse kinematics** — compute the desired module ground-velocity direction
   and speed from the commanded twist `(vx, vy, wz)` and the module offset.
2. **Steering-flip** (`enable_steering_flip`, default `true`) — the same wheel
   line can be reached at `θ` or `θ + π` with reversed spin; whichever branch is
   closer to the current module angle is chosen.
3. **Rate + angle limiting** — the module angle is advanced toward its target but
   clamped by `steering_rate_max` (default `5.0` rad/s, i.e. `rate_max · dt` per
   step) and hard-limited to `±steering_angle_max` (default `0.959` rad ≈ ±55°).
   The wheel spin is limited by `wheel_speed_max · wheel_radius`.
4. **Realized body twist** — after all four angles are updated to the values they
   could *actually* reach, the body twist `(rvx, rvy, rwz)` is recovered by
   **closed-form least-squares forward kinematics** from those angles (the
   symmetric module layout makes `Σx = Σy = 0`, so `rvx`, `rvy` are the mean
   module velocities and `rwz` is a least-squares fit). The pose is then
   integrated with this *realized* twist, not the commanded one.

Because the realized twist comes from the angles actually reached, **infeasible
"instant radius" demands produce degraded, penalized motion** rather than a
physically impossible instant response. Three steering-feasibility costs are
accumulated per step and added to the trajectory cost:

| Cost | Weight | Triggered by |
|------|--------|--------------|
| smoothness | `steering_smoothness_weight` (1.0) | total per-step change in module angle |
| saturation | `steering_saturation_weight` (8.0) | demanded angle exceeding `steering_angle_max` |
| realign | `steering_realign_weight` (15.0) | angle jump exceeding `steering_realign_threshold` (1.0 rad) |

At the start of each cycle the module angles are seeded from the measured body
twist (`seedSteerFromTwist`) so rate-limit continuity is preserved across cycles.

## 2. MPPI-H switching (3D ⇄ 4D sampling)

Reference: **MizuhoAOKI/mppi_swerve_drive_ros** (Aoki et al., IROS 2024).

Each control cycle selects **one** of two sampling cores; only the selected core
runs, and both share the nominal twist sequence `control_sequence_` as a
warm-start:

- **3D core (`Mode::THREE_D`)** — samples the body twist directly:
  `(vx, vy, wz)` with std devs `vx_std` / `vy_std` / `wz_std`. Good for accurate
  path tracking when already close to the plan.
- **4D core (`Mode::FOUR_D`)** — samples the **diagonal per-wheel** commands
  `(fl_steer, rr_steer, fl_vel, rr_vel)` with std devs `steer_std` (rad) and
  `drive_vel_std` (m/s), then maps them back to a body twist via forward
  kinematics (`control4DToTwist`). These samples are feasible by construction and
  explore steer-heavy maneuvers. The warm-start twist is seeded into the 4D
  nominal via `twistToControl4D`, and the optimized 4D result is folded back into
  the shared twist sequence via `control4DToTwist`.

**Mode selection** (`mode_switching_enabled`, default `true`): the robot's
tracking error against the pruned plan is measured (`trackingError`). If
`dist_err > dist_error_threshold` (0.5 m) **or** `|yaw_err| > yaw_error_threshold`
(0.5 rad), the 4D core is used to recover; otherwise the 3D core runs.

Regardless of the core used, the shared step and output are body twists, so the
plugin always emits a body `Twist (vx, vy, wz)`.

## 3. Additional techniques retained

| Technique | Reference | What it adds |
|-----------|-----------|--------------|
| **log-MPPI NLN sampling** | Mohamed et al., RA-L 2022 | Control noise is drawn from a Normal × Log-Normal mixture (`μ = −σ²/2`) for heavier tails / better exploration. Toggle `use_nln`; shape `ln_sigma`. |
| **DRA-MPPI risk cost** | dynamic risk-aware MPPI | Each rollout accumulates a collision probability `CP = 1 − Π(1 − pₜ)` from the costmap; `CP` is added as a weighted risk cost (`risk_weight`), graded costmap risk starts at `risk_cost_threshold`, and `CP > cp_threshold` incurs `collision_cost`. |
| **PA-MPPI smoothness / progress** | Zhai et al., RA-L 2026 | Action-change cost `‖Δu‖²` (`du_weight`) and progress reward `−c·max(0, dₖ₋₁ − dₖ)` (`progress_weight`), both computed on the realized twist. |
| **Adaptive sampling** | — | Probes the nominal rollout (`nominalProximity`); near obstacles it shrinks lateral (`vy`) sampling by `safety_vy_scale`. |
| **Near-goal convergence** | — | Within `goal_reach_threshold`, forward/twirl/progress shaping is disabled and speed is capped at `goal_approach_speed` so the robot settles onto the goal pose/heading. |
| **Output smoothing (anti-jerk)** | — | The emitted command is acceleration-limited (`vx/vy/wz_acc_lim` over `control_period`) and low-pass filtered (`command_smoothing`) in `smoothCommand`. |
| **Visualization** | — | With `visualize: true`, publishes the optimal rollout on `~/optimal_path` (`nav_msgs/Path`) and up to `viz_trajectories` candidate rollouts on `~/trajectories` (`visualization_msgs/MarkerArray`). |

## Algorithm (per control cycle)

1. Transform the global plan into the costmap frame, prune to `prune_distance`.
2. Seed the module angles from the measured twist for rate-limit continuity.
3. Compute tracking error and select the 3D or 4D sampling core (MPPI-H).
4. (adaptive) probe the nominal rollout; shrink `vy` sampling near obstacles.
5. Sample `batch_size` sequences (NLN or Gaussian) around the warm-started nominal.
6. Roll out each through the shared physically-correct 4WIDS step.
7. Score: steering feasibility, path align, costmap/obstacle, prefer-forward,
   anti-crab, anti-twirl, `‖Δu‖²`, progress reward, terminal goal dist/heading,
   and risk `CP` (with `collision_cost` above `cp_threshold`).
8. Exponential λ-weighted update `w = exp(−(S − minS)/λ)` on the active nominal;
   fold the 4D result back into the shared twist sequence if needed.
9. Smooth the first control, emit the body `Twist`, and shift the sequence.

## Parameters

Defaults below match the `configure()` `declareOrGet` calls / header initializers.

### Core MPPI

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `time_steps` | 40 | rollout horizon steps (× `model_dt` = 2.0 s) |
| `batch_size` | 2000 | sampled trajectories |
| `iteration_count` | 1 | optimization iterations per cycle |
| `model_dt` | 0.05 | rollout timestep [s] |
| `temperature` | 0.2 | path-integral softness λ |

### Body-twist limits & 3D sampling

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `vx_max` / `vx_min` | 1.0 / -0.5 | longitudinal speed limits [m/s] |
| `vy_max` | 0.1 | lateral (crab) speed limit [m/s] |
| `wz_max` | 1.5 | yaw-rate limit [rad/s] |
| `vx_std` / `vy_std` / `wz_std` | 0.5 / 0.05 / 0.5 | 3D-core noise std devs |

### log-MPPI NLN sampling

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `use_nln` | true | NLN (log-MPPI) vs plain Gaussian noise |
| `ln_sigma` | 0.6 | log-normal shape (tail heaviness) |

### Adaptive sampling

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `adaptive_sampling` | true | shrink `vy` sampling near obstacles |
| `safety_vy_scale` | 0.25 | `vy_std` scale applied when near obstacles |

### 4WIDS geometry & steering limits

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `module_x_offsets` | [0.265, 0.265, -0.265, -0.265] | module x offsets [FL,FR,RL,RR] [m] |
| `module_y_offsets` | [0.256, -0.256, 0.256, -0.256] | module y offsets [FL,FR,RL,RR] [m] |
| `wheel_radius` | 0.103 | wheel radius [m] |
| `steering_angle_max` | 0.959 | per-module angle limit [rad] (≈ ±55°) |
| `steering_rate_max` | 5.0 | per-module reorientation rate [rad/s] |
| `wheel_speed_max` | 50.0 | wheel angular speed limit [rad/s] |
| `steering_realign_threshold` | 1.0 | angle jump above which realign is penalized [rad] |
| `steering_smoothness_weight` | 1.0 | penalty on per-step angle change |
| `steering_saturation_weight` | 8.0 | penalty on demanded angle past the limit |
| `steering_realign_weight` | 15.0 | penalty on large angle jumps |
| `enable_steering_flip` | true | allow θ+π branch with reversed spin |

### MPPI-H mode switching (4D core)

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `mode_switching_enabled` | true | enable 3D ⇄ 4D switching |
| `dist_error_threshold` | 0.5 | position error to trigger 4D core [m] |
| `yaw_error_threshold` | 0.5 | heading error to trigger 4D core [rad] |
| `steer_std` | 0.3 | 4D-core steering-angle noise std [rad] |
| `drive_vel_std` | 0.3 | 4D-core drive-speed noise std [m/s] |

### DRA-MPPI risk-aware costs

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `risk_weight` | 20.0 | weight on collision probability `CP` |
| `cp_threshold` | 0.9 | `CP` above which `collision_cost` is applied |
| `risk_cost_threshold` | 128.0 | costmap value where graded risk begins |
| `collision_cost` | 1000.0 | penalty added above `cp_threshold` |

### PA-MPPI smoothness / progress

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `du_weight` | 0.5 | `‖Δu‖²` action-change smoothness |
| `action_weight` | 0.0 | `‖u‖²` magnitude penalty |
| `progress_weight` | 5.0 | reward for closing distance to goal |

### Classic critics & goal handling

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `goal_weight` | 5.0 | distance-to-goal cost |
| `goal_angle_weight` | 3.0 | goal-heading alignment cost |
| `goal_angle_threshold` | 0.5 | distance under which heading is scored [m] |
| `goal_reach_threshold` | 1.2 | distance under which near-goal mode engages [m] |
| `goal_approach_speed` | 0.3 | speed cap when near goal [m/s] |
| `path_align_weight` | 2.0 | nearest-plan-point alignment cost |
| `obstacle_weight` | 2.0 | graded costmap cost |
| `prefer_forward_weight` | 15.0 | penalty on reverse motion |
| `crab_weight` | 10.0 | penalty on lateral (crab) motion |
| `twirling_weight` | 2.0 | penalty on spurious yaw rate |
| `prune_distance` | 1.7 | plan pruning arc length [m] |
| `transform_tolerance` | 0.1 | TF lookup tolerance [s] |
| `consider_unknown_as_obstacle` | false | treat unknown cells as lethal |

### Output smoothing (anti-jerk)

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `control_period` | 0.05 | control loop period used for accel limits [s] |
| `vx_acc_lim` / `vy_acc_lim` / `wz_acc_lim` | 2.5 / 2.5 / 3.2 | command acceleration limits |
| `command_smoothing` | 0.6 | low-pass blend factor (0–1) |

### Visualization

| Parameter | Default | Meaning |
|-----------|--------:|---------|
| `visualize` | false | publish `~/optimal_path` and `~/trajectories` |
| `viz_trajectories` | 30 | number of candidate rollouts drawn |

## Usage — drop-in `FollowPath` replacement

```yaml
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "swerve_mppi_controller::SwerveMPPIController"
      time_steps: 40
      model_dt: 0.05
      batch_size: 2000
      temperature: 0.2
      # log-MPPI
      use_nln: true
      ln_sigma: 0.6
      # 4WIDS model + steering limits
      steering_angle_max: 0.959
      steering_rate_max: 5.0
      enable_steering_flip: true
      # MPPI-H switching
      mode_switching_enabled: true
      dist_error_threshold: 0.5
      yaw_error_threshold: 0.5
      steer_std: 0.3
      drive_vel_std: 0.3
      # DRA-MPPI risk
      risk_weight: 20.0
      cp_threshold: 0.9
      # PA-MPPI smoothness / progress
      du_weight: 0.5
      progress_weight: 5.0
      # body-twist limits
      vx_max: 1.0
      vx_min: -0.5
      vy_max: 0.1
      wz_max: 1.5
      # near-goal + smoothing
      goal_reach_threshold: 1.2
      goal_approach_speed: 0.3
      command_smoothing: 0.6
      visualize: true
```

Build and run:

```bash
colcon build --packages-select swerve_mppi_controller antbot_navigation
source install/setup.bash
ros2 launch antbot_navigation navigation.launch.py mode:=sim world:=depot
```

> **Note on DRA-MPPI:** the full method reasons about *dynamic* obstacles with
> predicted (possibly non-Gaussian) future motion. Nav2's costmap is static per
> cycle, so here the collision-probability machinery is driven by the costmap
> inflation gradient. The per-trajectory `CP` + threshold structure is in place,
> so plugging in a dynamic-obstacle predictor later is a localized change.
