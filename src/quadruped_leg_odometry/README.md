# quadruped_leg_odometry

Leg-kinematics + IMU odometry (**LKO**). One module, two sub-components:

- **IMU attitude** (`imu_attitude.py`) — uses the orientation quaternion from
  `/imu/data` when the source provides one (Gazebo does). Falls back to a
  Mahony-style complementary filter (gyro integration + accelerometer tilt
  correction) for real ICM-42688-class hardware that outputs only rates and
  specific force. Yaw is gyro-only in that mode and drifts.
- **Leg odometry** (`kinematics.py` + `leg_odometry_node.py`) — forward
  kinematics and geometric Jacobians for all four legs from `/joint_states`,
  using the shared `quadruped_kinematics` package (Spot Micro geometry, the
  same source the gait controller and the URDF consistency test use).
  Each stance foot is stationary in the world, so
  `v_base = -(ω × p_foot + J q̇)`. Stance feet are detected by their motion: a
  foot stands when the `v_base` it implies fits a first guess of the body
  velocity, which comes from the lowest feet along gravity
  (`stance_height_band`), smoothed over 0.2 s. The estimates are averaged and
  integrated with the IMU attitude into an odometry pose.

```
/joint_states ──► FK + Jacobians ─┐
/imu/data     ──► attitude, ω ────┴─► /odom_lko  (nav_msgs/Odometry)
```

## Interface

| Topic | Type | Direction |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | in |
| `/imu/data` | `sensor_msgs/Imu` | in |
| `/odom_lko` | `nav_msgs/Odometry` | out (`odom` → `base_link`, twist in `base_link`) |

- **No TF by default.** `odom→base_link` belongs to the robot_localization EKF
  (or the sim ground-truth publisher). `publish_tf:=true` is for when nothing
  else owns the edge — Gazebo's `localization_mode:=lko` (the stereo-sim
  profiles) or standalone debugging — never alongside another publisher of
  the same edge.
- **Pose starts at the body's height above the ground**
  (`init_height_from_feet`, default true): z is set once, from the first
  joint state, to the lowest foot's depth along gravity plus `foot_radius`
  (0.015 m, URDF). A map built in `odom` then has the ground at z ≈ 0, like
  ground truth. Set it false to start at z = 0.
- **Covariances are meaningful.** Twist covariance is the per-sample estimate
  (inflated ×100 when fewer than two feet are in stance, where the lever arm
  is unobservable). Pose covariance grows with traveled distance and turned
  angle — integrated leg odometry drifts; fuse the twist, not the pose.
- Assumes `imu_link` is co-located and axis-aligned with `base_link`
  (true in the URDF: `imu_joint` origin is identity).

## Run

```bash
# In the container (started via root docker-compose)
ros2 launch quadruped_leg_odometry leg_odometry.launch.py use_sim_time:=true

# Standalone debug with its own TF (nothing else on odom->base_link!)
ros2 launch quadruped_leg_odometry leg_odometry.launch.py publish_tf:=true
```

Environment variables (compose): `USE_SIM_TIME`, `JOINT_STATES_TOPIC`,
`IMU_TOPIC`, `ODOM_LKO_TOPIC`, `LKO_PUBLISH_TF`.

Gazebo with LKO as the localization (stereo-sim profiles):
`LOCALIZATION_MODE=lko` makes Gazebo publish only the static `map→odom` plus
`/odom_ground_truth` (topic, no TF), and `LKO_PUBLISH_TF=true` hands
`odom→base_link` to this node.

## Validation against ground truth (sim)

```bash
ros2 topic echo /odom_lko --field twist.twist.linear
ros2 topic echo /odom_ground_truth --field twist.twist.linear
```

Drive with the keyboard controller and compare integrated pose drift:
LKO x/y should track ground truth within a few % of distance traveled on
flat ground; slip and stance-transition errors accumulate as drift.

## Known limits

- Feet near touchdown/liftoff can still count as stance while they move; their
  world velocity pollutes the horizontal average slightly. Acceptable at
  trot; revisit with the URDF foot-contact sensors (`FL_foot_contact` etc.,
  not yet bridged to ROS) if drift is dominated by transitions.
- While feet swing, vertical motion relative to the body's own floor counts
  only up to 0.02 m/s. Climbing is seen through the pitch of the body: a robot
  that keeps its body level on a slope loses part of the height.
- Robot geometry constants are duplicated from the URDF/gait controller
  (`kinematics.py` — must match URDF properties).
