# Real MID360S + D455 + PX4 EKF Fused Odom to EGO-Planner Validation

This repository records a no-arm module-level validation of real sensor inputs into ROS2 EGO-Planner:

```text
MID360S + IMU
  -> FAST-LIO2
  -> /Odometry
  -> PX4 External Vision
  -> PX4 EKF
  -> /fmu/out/vehicle_odometry
  -> /ego/fused_odom
  -> EGO-Planner odom input

MID360S registered cloud + D455 depth cloud
  -> filtering / crop / voxel / frame alignment
  -> /perception/obstacles_cloud
  -> EGO-Planner obstacle input
```

## Safety Scope

This is **not** a flight-control repository.

- No arm command.
- No takeoff command.
- No motor test.
- No PX4 Offboard setpoint publisher.
- No real closed-loop flight.
- The PX4 control input topics were audited with publisher count `0` for:
  - `/fmu/in/vehicle_command`
  - `/fmu/in/trajectory_setpoint`
  - `/fmu/in/offboard_control_mode`

## Hardware / Runtime Context

- ROS2: Jazzy
- Flight controller: Pixhawk/PX6C running PX4
- LiDAR: MID360S through Livox driver and FAST-LIO2
- Depth camera: Intel RealSense D455
- Planner: ROS2 EGO-Planner
- PX4 bridge: Micro XRCE-DDS over serial

## Main Artifacts

```text
scripts/
  px4_vehicle_odometry_to_ros_odom.py
  ego_obstacle_cloud_mux.py
rviz/
  ego_real_lidar_camera_ekf_validation.rviz
reports/
  ego_real_lidar_camera_ekf_fused_obstacle_input_validation_2026-05-30.md
evidence/
  ego_real_lidar_camera_ekf_validation_rviz_2026-05-30.png
```

## Verified Outputs

- PX4 EKF fused odometry was bridged from `/fmu/out/vehicle_odometry` to `/ego/fused_odom`.
- EGO-Planner subscribed to `/drone_0_ego_fused_odom`.
- MID360S `/cloud_registered` and D455 `/camera/d455_forward_down/depth/color/points` were filtered and fused.
- EGO-Planner subscribed to `/drone_0_perception_obstacles_cloud`.
- EGO local occupancy output `/drone_0_grid/grid_map/occupancy_inflate` was published.
- RViz displayed raw/filtered/fused clouds, fused odom, and EGO occupancy output.

## Current Extrinsics Used for Validation

Measured installation assumptions used in the latest run:

```text
camera_init / MID360 frame -> px6c_frame:
  translation: [0.07, 0.0, 0.0] m
  rotation: identity

px6c_frame -> d455_forward_down_link:
  translation: [0.07, 0.0, -0.05] m
  rotation: identity

camera_init / MID360 frame -> d455_forward_down_link:
  translation: [0.14, 0.0, -0.05] m
  rotation: identity
```

These values are suitable for module-level visualization and input validation. They are not a replacement for a full calibration workflow before flight.

## Run Snippets

PX4 fused odometry bridge:

```bash
python3 scripts/px4_vehicle_odometry_to_ros_odom.py \
  --input-topic /fmu/out/vehicle_odometry \
  --output-topic /ego/fused_odom \
  --extra-output-topic drone_0_ego_fused_odom \
  --frame-id camera_init \
  --child-frame-id base_link \
  --zero-initial-position YES \
  --summary /tmp/px4_vehicle_odometry_to_ego_fused_odom_summary.json
```

Obstacle cloud mux:

```bash
python3 scripts/ego_obstacle_cloud_mux.py \
  --lidar-topic /cloud_registered \
  --camera-topic /camera/d455_forward_down/depth/color/points \
  --output-frame camera_init \
  --lidar-filtered-topic /perception/mid360_filtered_cloud \
  --camera-filtered-topic /perception/d455_filtered_cloud \
  --merged-topic /perception/obstacles_cloud \
  --ego-merged-topic drone_0_perception_obstacles_cloud \
  --camera-tx 0.14 \
  --camera-ty 0.0 \
  --camera-tz -0.05 \
  --summary /tmp/ego_obstacle_cloud_mux_summary.json
```

RViz:

```bash
rviz2 -d rviz/ego_real_lidar_camera_ekf_validation.rviz
```

## Evidence

Detailed validation report:

- [reports/ego_real_lidar_camera_ekf_fused_obstacle_input_validation_2026-05-30.md](reports/ego_real_lidar_camera_ekf_fused_obstacle_input_validation_2026-05-30.md)

RViz screenshot:

![RViz validation screenshot](evidence/ego_real_lidar_camera_ekf_validation_rviz_2026-05-30.png)

## Known Limitations

- This is a module-level input validation, not a flight-ready system.
- D455/LiDAR/PX6C extrinsics should be measured and calibrated before flight.
- EGO trajectory output to PX4 Offboard was intentionally not connected in this real-hardware validation.
- The point cloud parameters are conservative and may need retuning for the final environment.
