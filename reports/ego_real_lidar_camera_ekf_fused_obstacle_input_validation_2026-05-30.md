# EGO Real LiDAR + D455 + PX4 EKF Fused Odom Validation

Date: 2026-05-30
Mode: no-arm module validation only. No arm, no takeoff, no offboard control command, no motor command.

## 1. Current Stage Goal

Validate this module chain:

FAST-LIO odom -> PX4 External Vision -> PX4 EKF fused odometry -> EGO current odom input

and:

MID360S/FAST-LIO registered cloud + D455 depth cloud -> filtering/downsample/crop/temp transform -> EGO obstacle cloud input

## 2. Verified Chain

Localization chain:

- FAST-LIO odom source: `/Odometry`
- PX4 External Vision input: `/fmu/in/vehicle_visual_odometry`
- PX4 EKF fused output used by ROS2: `/fmu/out/vehicle_odometry`
- EGO odom bridge output:
  - human-readable: `/ego/fused_odom`
  - EGO launch alias: `/drone_0_ego_fused_odom`
- EGO node subscribed to `/drone_0_ego_fused_odom`: yes

Obstacle chain:

- MID360S current-frame registered cloud: `/cloud_registered`
- D455 depth point cloud: `/camera/d455_forward_down/depth/color/points`
- Filtered MID360S cloud: `/perception/mid360_filtered_cloud`
- Filtered D455 cloud: `/perception/d455_filtered_cloud`
- Merged obstacle cloud:
  - human-readable: `/perception/obstacles_cloud`
  - EGO launch alias: `/drone_0_perception_obstacles_cloud`
- EGO node subscribed to `/drone_0_perception_obstacles_cloud`: yes
- EGO local occupancy output: `/drone_0_grid/grid_map/occupancy_inflate`

## 3. Final Chain vs Temporary Chain

Final intended odom input is PX4 EKF fused odom, not FAST-LIO raw odom.

Current validation odom input:

- Source: `/fmu/out/vehicle_odometry`
- Bridge: `/home/yizhi/uav/scripts/px4_vehicle_odometry_to_ros_odom.py`
- Output: `/ego/fused_odom` and `/drone_0_ego_fused_odom`
- Conversion: PX4 NED/FRD -> ROS ENU/FLU
- Local alignment: initial position zeroed for EGO local validation
- Summary: `/tmp/px4_vehicle_odometry_to_ego_fused_odom_summary.json`

Frame alignment items:

- `world -> camera_init`: temporary static transform, identity.
- `camera_init -> px6c_frame`: measured translation `[0.07, 0.0, 0.0]` m, identity rotation.
- `px6c_frame -> d455_forward_down_link`: measured translation `[0.07, 0.0, -0.05]` m, identity rotation.
- Effective `camera_init -> d455_forward_down_link`: `[0.14, 0.0, -0.05]` m, identity rotation.
- `body -> base_link`: temporary static transform, identity.
- The D455/PX6C/LiDAR offsets are tape-measured installation values for module validation. They should still be replaced by a full calibration before flight or quantitative planning validation.

## 4. Commands Used

External Vision bridge:

```bash
source /opt/ros/jazzy/setup.bash
source /home/yizhi/drone_ws/px4_msgs_1_16_ws_20260525/install/setup.bash
python3 /home/yizhi/uav/scripts/bridge_lio_to_px4_visual_odometry_candidate.py --input-topic /Odometry --px4-topic /fmu/in/vehicle_visual_odometry --frame-mode enu_flu_to_ned_frd --allow-publish YES --duration 900 --summary /tmp/lio_to_px4_ev_for_ego_fullchain_summary.json
```

PX4 fused odom bridge:

```bash
source /opt/ros/jazzy/setup.bash
source /home/yizhi/drone_ws/px4_msgs_1_16_ws_20260525/install/setup.bash
python3 /home/yizhi/uav/scripts/px4_vehicle_odometry_to_ros_odom.py --input-topic /fmu/out/vehicle_odometry --output-topic /ego/fused_odom --extra-output-topic drone_0_ego_fused_odom --frame-id camera_init --child-frame-id base_link --zero-initial-position YES --summary /tmp/px4_vehicle_odometry_to_ego_fused_odom_summary.json
```

Obstacle cloud mux:

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/yizhi/uav/scripts/ego_obstacle_cloud_mux.py --lidar-topic /cloud_registered --camera-topic /camera/d455_forward_down/depth/color/points --output-frame camera_init --lidar-filtered-topic /perception/mid360_filtered_cloud --camera-filtered-topic /perception/d455_filtered_cloud --merged-topic /perception/obstacles_cloud --ego-merged-topic drone_0_perception_obstacles_cloud --camera-tx 0.14 --camera-ty 0.0 --camera-tz -0.05 --summary /tmp/ego_obstacle_cloud_mux_summary.json
```

EGO:

```bash
source /opt/ros/jazzy/setup.bash
source /home/yizhi/ros2_ego_ws/install/setup.bash
ros2 launch ego_planner advanced_param.launch.py drone_id:=0 odometry_topic:=ego_fused_odom cloud_topic:=perception_obstacles_cloud flight_type:=1 map_size_x_:=20.0 map_size_y_:=20.0 map_size_z_:=4.0 max_vel:=1.0 max_acc:=1.5 planning_horizon:=5.0
```

RViz:

```bash
source /opt/ros/jazzy/setup.bash
source /home/yizhi/ros2_ego_ws/install/setup.bash
rviz2 -d /home/yizhi/uav/reports/ego_real_lidar_camera_ekf_validation.rviz
```

## 5. Topic List and Frequency

Key topics:

- `/livox/lidar`: `livox_ros_driver2/msg/CustomMsg`, Livox custom format for FAST-LIO.
- `/Odometry`: `nav_msgs/msg/Odometry`, about 10 Hz, frame `camera_init`, child `body`.
- `/path`: `nav_msgs/msg/Path`, frame `camera_init`, comparison only.
- `/cloud_registered`: `sensor_msgs/msg/PointCloud2`, about 10 Hz, frame `camera_init`, about 664 raw current-frame points in sample.
- `/Laser_map`: `sensor_msgs/msg/PointCloud2`, frame `camera_init`, about 2.7M points in sample, not suitable as direct EGO input.
- `/camera/d455_forward_down/depth/image_rect_raw`: `sensor_msgs/msg/Image`, about 23 Hz, frame `d455_forward_down_depth_optical_frame`.
- `/camera/d455_forward_down/depth/camera_info`: `sensor_msgs/msg/CameraInfo`, frame `d455_forward_down_depth_optical_frame`.
- `/camera/d455_forward_down/depth/color/points`: `sensor_msgs/msg/PointCloud2`, frame `d455_forward_down_depth_optical_frame`, raw sample about 143,536 points.
- `/fmu/in/vehicle_visual_odometry`: `px4_msgs/msg/VehicleOdometry`.
- `/fmu/out/vehicle_odometry`: `px4_msgs/msg/VehicleOdometry`, about 110 Hz.
- `/fmu/out/vehicle_local_position`: exists in ROS2 graph, but ROS2 echo did not receive live samples during this run; PX4 NSH listener showed valid local position earlier.
- `/ego/fused_odom`: `nav_msgs/msg/Odometry`, PX4 EKF fused odom bridge output.
- `/drone_0_ego_fused_odom`: EGO odom alias, EGO subscribed.
- `/perception/mid360_filtered_cloud`: filtered LiDAR cloud, sample about 408 points.
- `/perception/d455_filtered_cloud`: filtered D455 cloud, sample about 662 points.
- `/perception/obstacles_cloud`: merged obstacle cloud, sample about 1070 points, about 3.3 Hz.
- `/drone_0_perception_obstacles_cloud`: EGO cloud alias, EGO subscribed.
- `/drone_0_grid/grid_map/occupancy_inflate`: EGO local occupancy output, sample width 3229, about 9 Hz, frame `world`.

## 6. Frame and TF

Observed frames:

- FAST-LIO odom/cloud frame: `camera_init`
- FAST-LIO body child frame: `body`
- D455 point cloud frame: `d455_forward_down_depth_optical_frame`
- EGO odom output frame: `camera_init`
- EGO child frame: `base_link`
- EGO occupancy output frame: `world`

TF added:

- `world -> camera_init`: identity.
- `camera_init -> px6c_frame`: `[0.07, 0.0, 0.0]` m, identity rotation.
- `px6c_frame -> d455_forward_down_link`: `[0.07, 0.0, -0.05]` m, identity rotation.
- `body -> base_link`: identity.

TF checks:

- `camera_init -> d455_forward_down_link`: `[0.140, 0.000, -0.050]` m, identity rotation.
- `world -> d455_forward_down_depth_optical_frame`: connected after TF.
- `world -> body`: connected.
- `base_link`: connected after temporary `body -> base_link`.

## 7. PX4 External Vision and EKF State

External Vision bridge summary:

- Received from `/Odometry`: 3816
- Published to `/fmu/in/vehicle_visual_odometry`: 3816
- Dropped: 0
- Arm commands: 0
- Setpoints: 0

PX4-side evidence from NSH during the run:

- `uxrce_dds_client status`: Running, connected, serial.
- `Payload rx` became non-zero after QoS fix.
- `listener vehicle_visual_odometry 1`: PX4 received EV odom, quality 100.
- `listener estimator_aid_src_ev_pos/ev_hgt/ev_yaw/ev_vel`: `fusion_enabled=True`, `innovation_rejected=False`, `fused=True`.
- `listener vehicle_local_position 1`: `xy_valid=True`, `z_valid=True`, `v_xy_valid=True`, `v_z_valid=True`, `dead_reckoning=False`.

Current ROS2 fused source used for EGO:

- `/fmu/out/vehicle_odometry`, because it was live in ROS2 at about 110 Hz.
- `/fmu/out/vehicle_local_position` was valid in PX4 NSH, but ROS2 echo did not receive live samples in this run.

## 8. EGO Inputs

EGO current odom input:

- Final validation input: `/drone_0_ego_fused_odom`
- Source: PX4 EKF `/fmu/out/vehicle_odometry`
- Not using FAST-LIO raw `/Odometry` as final EGO odom.

EGO obstacle cloud input:

- Final validation input: `/drone_0_perception_obstacles_cloud`
- Source: merged `/cloud_registered` + `/camera/d455_forward_down/depth/color/points`
- Mux/filter script: `/home/yizhi/uav/scripts/ego_obstacle_cloud_mux.py`

EGO output:

- `/drone_0_grid/grid_map/occupancy_inflate` publishes occupancy/local map.
- EGO state is `WAIT_TARGET`, because `flight_type:=1` manual target mode was used for no-arm input validation.

## 9. Filtering Parameters

LiDAR:

- Source: `/cloud_registered`
- Range: 0.25 to 15.0 m
- Z crop: -2.0 to 3.0 m
- Voxel: 0.10 m
- Max points: 12000

D455:

- Source: `/camera/d455_forward_down/depth/color/points`
- Depth: 0.25 to 5.0 m
- Transform: optical axes converted to body axes, then translated into `camera_init` by `[0.14, 0.0, -0.05]` m.
- X crop: 0.25 to 5.0 m
- Y crop: -3.0 to 3.0 m
- Z crop: -1.5 to 2.0 m
- Voxel: 0.15 m
- Max points: 8000

## 10. RViz

RViz config:

- `/home/yizhi/uav/reports/ego_real_lidar_camera_ekf_validation.rviz`

RViz screenshot:

- `/home/yizhi/uav/reports/ego_real_lidar_camera_ekf_validation_rviz_2026-05-30.png`

Configured displays:

- MID360 registered raw: `/cloud_registered`
- MID360 filtered: `/perception/mid360_filtered_cloud`
- D455 raw depth cloud: `/camera/d455_forward_down/depth/color/points`
- D455 filtered: `/perception/d455_filtered_cloud`
- Merged obstacle cloud: `/perception/obstacles_cloud`
- EGO occupancy inflate: `/drone_0_grid/grid_map/occupancy_inflate`
- PX4 EKF fused odom: `/ego/fused_odom`
- FAST-LIO path: `/path`

Initial SSH GUI launch failed due X/Wayland authorization:

- `qt.qpa.xcb: could not connect to display :0`
- `Unable to open display`

Resolved by launching RViz through Xwayland with the active mutter Xauthority file:

```bash
DISPLAY=:0 XAUTHORITY=/run/user/1000/.mutter-Xwaylandauth.HA86P3 rviz2 -d /home/yizhi/uav/reports/ego_real_lidar_camera_ekf_validation.rviz
```

RViz process verified:

- `rviz2 -d /home/yizhi/uav/reports/ego_real_lidar_camera_ekf_validation.rviz`
- RViz log subscribed to `/cloud_registered`, `/camera/d455_forward_down/depth/color/points`, `/perception/mid360_filtered_cloud`, `/perception/d455_filtered_cloud`, `/perception/obstacles_cloud`, `/drone_0_grid/grid_map/occupancy_inflate`.

Manual fallback from the Ubuntu desktop terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/yizhi/ros2_ego_ws/install/setup.bash
rviz2 -d /home/yizhi/uav/reports/ego_real_lidar_camera_ekf_validation.rviz
```

## 11. Current Problems and Risks

1. D455 external transform currently uses tape-measured offsets: LiDAR/camera_init -> PX6C `[0.07, 0, 0]` m and PX6C -> D455 `[0.07, 0, -0.05]` m. This is acceptable for module validation, but real calibration is still required before flight.
2. `/fmu/out/vehicle_local_position` was valid inside PX4 NSH, but did not stream live through ROS2 echo during this run. `/fmu/out/vehicle_odometry` was live and used instead.
3. PX4 `heading_good_for_control` was previously false. This is acceptable for no-arm module validation, but not acceptable as flight-control admission.
4. EGO occupancy frame is `world` while sensor/local frame is `camera_init`; temporary `world -> camera_init` identity TF was used for RViz.
5. D455 RealSense driver showed occasional frame corruption/incomplete frame warnings earlier; point cloud still published, but noise/stability should be monitored.
6. No real flight, no arming, no offboard closed-loop validation was performed.

Safety audit:

- `/fmu/in/vehicle_command`: publisher count 0.
- `/fmu/in/trajectory_setpoint`: publisher count 0.
- `/fmu/in/offboard_control_mode`: publisher count 0.
- Added bridge/filter scripts do not publish `VehicleCommand`, `TrajectorySetpoint`, or `OffboardControlMode`.
- The validation scripts report `arm_commands_published: 0` and `setpoints_published: 0`.

## 12. Result

- MID360S point cloud visible/usable in ROS2: yes, via `/cloud_registered`.
- D455 depth image and depth cloud visible/usable in ROS2: yes.
- PX4 External Vision input from FAST-LIO: yes.
- PX4 EKF fused odom available to EGO: yes, via `/fmu/out/vehicle_odometry -> /ego/fused_odom -> /drone_0_ego_fused_odom`.
- EGO subscribed to fused odom: yes.
- EGO subscribed to obstacle cloud: yes.
- EGO local occupancy output: yes.
- Point cloud fusion node used: yes.
- RViz config generated: yes.
- RViz GUI opened on Ubuntu desktop: yes, through Xwayland/Xauthority.
- RViz screenshot saved: `/home/yizhi/uav/reports/ego_real_lidar_camera_ekf_validation_rviz_2026-05-30.png`.

## 13. Interview Notes

- EGO needs odom plus point cloud: odom gives current state; point cloud gives obstacle geometry.
- EGO should use PX4 EKF fused odom because PX4 controller and planner should share the same state estimate口径.
- FAST-LIO odom is a perception estimate; PX4 EKF fused odom is the flight-stack estimator output after external vision/IMU/baro/etc fusion; EGO odom input is the planner-facing ROS `nav_msgs/Odometry` bridge.
- PX4 External Vision is the interface that sends VIO/LIO pose into EKF.
- LiDAR cloud is better for wider geometric structure; D455 depth cloud is denser at short forward range.
- Two point clouds must be in one coordinate system before being merged.
- TF tree explains the transform relation between map/odom/body/sensor frames.
- Raw point clouds should not be sent directly to EGO because density and irrelevant/self points increase CPU cost and false obstacles.
- Voxel filter reduces point count; crop box removes irrelevant space/self body; range filter removes too-close/too-far/noisy points.
- This stage is obstacle input validation, not a flight closed loop.
- No-arm validation must come before any offboard or real flight test.

## 14. Next Steps

1. Measure and set real LiDAR-body-camera-PX6C extrinsics.
2. Stabilize and document FAST-LIO odom -> PX4 EKF fusion health gates.
3. Prefer `/fmu/out/vehicle_local_position` if ROS2 output is restored; otherwise keep `/fmu/out/vehicle_odometry` as fused odom source.
4. Verify EGO trajectory output in no-arm observer mode only.
5. Then test EGO trajectory -> PX4 Offboard observer without arming.
6. Only after no-arm validation, move to PX6C HIL or real low-risk testing.
