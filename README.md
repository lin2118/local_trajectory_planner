# Local Trajectory Planner (ROS 2) — Pure Pursuit + Reactive Obstacle Avoidance

This repository contains a ROS 2 node that converts a **global path** into **Ackermann steering + speed commands** for an ego vehicle. The controller performs **Pure Pursuit path tracking** and includes a **reactive obstacle-avoidance layer** driven by LiDAR-based obstacle detection (clustered obstacle points).

---

## Overview

The `TrajectoryController` node subscribes to Localization, Path Planner, Signal Identifier, and obstacle perception topics. It continuously computes motion commands and publishes steering angle and velocity to follow the planned path safely.

### Key capabilities
- Path tracking using **Pure Pursuit** with a **velocity-dependent lookahead**
- Automatic stopping for **red traffic light**
- Automatic stopping / avoidance behavior based on **LiDAR-derived obstacles**
- **Obstacle latching** (prevents oscillation due to noisy detections)

---

## Node

- **Node name:** `trajectory_controller`

---

## Interfaces

### Subscribers

| Topic | Type | Description |
|------|------|-------------|
| `/odom` | `nav_msgs/msg/Odometry` | Current vehicle pose and velocity (Localization). |
| `/planned_path` | `nav_msgs/msg/Path` | Global path waypoints (Path Planner). |
| `/traffic_light_go` | `std_msgs/msg/Bool` | Traffic light flag from Signal Identifier. `False = stop`, `True = go`. |
| `/obstacle_on_path` | `std_msgs/msg/Bool` | Safety flag from obstacle-lane/zone logic. `True = obstacle on path`. |
| `/filtered_obstacles` | `custom_msg/msg/ObstacleArray` | Obstacle list derived from LiDAR clustering and filtering. Used for latching and avoidance logic (e.g., obstacle centroid in world frame). |

### Publishers

| Topic | Type | Description |
|------|------|-------------|
| `/ackermann_drive` | `ackermann_msgs/msg/AckermannDrive` | Commanded steering angle (deg) and speed (m/s). |
| `/dest_reached` | `std_msgs/msg/Bool` | `True` when destination reached; `False` when waiting/stopped due to obstacle/signal. |

---

## Functional Description (Pure Pursuit)

1. The controller waits until both `/odom` and a valid `/planned_path` are received.
2. It tracks the path using a **current waypoint index**, updated in two ways:
   - **Incremental update:** advance when within `waypoint_tolerance` of the current waypoint.
   - **Re-alignment update:** if incremental update fails, re-align to the closest waypoint **ahead** of the vehicle (dot-product heading test) to avoid getting stuck on already-passed waypoints.
3. Lookahead distance is computed using vehicle speed:
   - `Ld = clamp(L_min + kv * v, L_min, L_max)`
4. A target (“carrot”) waypoint is selected by walking forward along the path until accumulated distance exceeds `Ld`.
5. Steering is computed using the Pure Pursuit geometry:
   - `alpha = angle_to_carrot - yaw`
   - `delta = atan2(2 * wheelbase * sin(alpha) / dist_to_carrot, 1)`
   - Steering is clamped to ±30 degrees.
6. Speed behavior:
   - Reduced on turns (quadratic reduction based on steering magnitude)
   - Reduced near the final waypoint (smooth deceleration)
7. Stop conditions:
   - Red traffic light (`/traffic_light_go == False`)
   - Destination reached (within `final_stop_tolerance`)
   - Obstacle conditions (see next section)

---

## Reactive Obstacle Avoidance (LiDAR-driven, with Latching)

Obstacle perception is assumed to come from a LiDAR processing pipeline that:
1. Converts LaserScan points into Cartesian points,
2. Clusters points (e.g., DBSCAN),
3. Publishes filtered obstacles (e.g., centroid/geometry) on `/filtered_obstacles`,
4. Optionally publishes a safety flag `/obstacle_on_path`.

### Obstacle latching (anti-oscillation)
To prevent unstable behavior from fluctuating obstacle detections, the controller **latches** an obstacle once it is detected:
- The first obstacle in `/filtered_obstacles` is captured once.
- The obstacle is stored in both:
  - **world frame** (e.g., centroid `(cx, cy)`), and
  - **vehicle-local frame** `(lx, ly)` computed from current pose and yaw.
- The latch is held until the avoidance maneuver completes (or a reset condition is met), preventing constant target switching.

### Avoidance target selection (lateral shift around obstacle)
When an obstacle is latched:
1. The controller selects a waypoint **beyond the obstacle** from the current global path:
   - Find the first waypoint whose forward local-x is greater than `(obs_lx + margin)`.
2. It computes a lateral target offset relative to the path heading:
   - Determine which side the obstacle lies on using `ly` in vehicle frame.
   - If obstacle is on the left, generate a target shifted to the right (and vice versa).
   - Offset is applied perpendicular to the path direction.

### Steering & speed during avoidance
- The controller steers toward the lateral target using a Pure Pursuit-style steering law.
- A steering bias is applied to consistently steer away from the obstacle side (deterministic behavior).
- Speed is capped in avoidance mode and reduced as the target is approached.
- The vehicle stops once the lateral target is reached (distance threshold), after which normal tracking can resume.

---

## Parameters (as currently implemented)

- `wheelbase = 0.50`
- `speed_nominal ≈ 0.40 m/s`
- `minimum_speed = 0.10 m/s`
- `waypoint_tolerance = 0.15 m`
- `final_stop_tolerance = 0.25 m`
- Lookahead:
  - `L_min = 0.45 m`
  - `L_max = 0.50 m`
  - `kv = 0.5`

---

## Installation & Build

```bash
cd ~/your_ws/src
git clone <https://github.com/lin2118/local_trajectory_planner.git>

cd ~/your_ws
colcon build --packages-select <local_trajectory_planner>
source install/setup.bash
