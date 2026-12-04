# GreenSwip Robotics Software & AI Assignment

**Candidate:** Akshita Rajesh Sharma  
**Environment:** Ubuntu Linux, ROS 2 Jazzy, Python, OpenCV and RViz2

## Project Overview

This project implements three robotics software modules covering localization, perception-based control, hardware safety logic and waypoint navigation for an Ackermann-steered vehicle.

### Vehicle Specifications

- Length: 0.8 m
- Width: 0.6 m
- Minimum turning radius: 1.2 m
- Maximum linear velocity: 0.5 m/s
- Maximum angular velocity: 0.8 rad/s

## Module A: Localization and Sensor Fusion

An Extended Kalman Filter (EKF) is used to fuse wheel odometry and IMU measurements.

### Improvements

- Increased sensor timeout from 0.01 to 0.2 seconds.
- Revised sensor fusion configuration.
- Added the missing IMU static transform.
- Enabled prediction to the current time and corrected publication.
- Restored stable output at approximately 30 Hz.

### Execution

Run each command in a separate terminal from the project directory.

```bash
python3 mock_sensors.py
```

```bash
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id imu_link
```

```bash
ros2 run robot_localization ekf_node --ros-args --params-file ekf_buggy.yaml
```

```bash
ros2 topic hz /odometry/filtered
```

```bash
rviz2 -d localization.rviz
```

### Results

| Measurement | Frequency |
|---|---|
| Initial configuration | 29.999 Hz |
| Intermediate configuration | 19.999 Hz |
| Final configuration | 29.996 Hz |

The final publishing interval was approximately 33–34 ms. The connected TF hierarchy and circular trajectory were visualized in RViz2.

## Module B: Vision-Based Control and Safety

The vision controller uses HSV color segmentation and centroid detection to track the target in the supplied video.

### Features

- Center deadband to reduce steering jitter.
- Low-pass filtering for smoother angular commands.
- Velocity limits and turn-dependent speed reduction.
- Manual override with explicit zero-Twist commands.
- Frame watchdog with a 0.5-second threshold.
- Immediate stop at video end.

### Execution

```bash
python3 Vision_control_starter.py
```

Monitor velocity commands:

```bash
ros2 topic echo /cmd_vel
```

Activate manual override:

```bash
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
```

Release manual override:

```bash
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```

### Results

Non-zero movement commands were observed during tracking. Zero velocity was observed during manual override and after the video ended. Watchdog activation was also observed in the terminal logs.

## Module C: Nav2 Configuration and Waypoint Navigation

### Configuration

- Controller: Regulated Pure Pursuit
- Planner: Smac Hybrid-A*
- Motion model: DUBIN
- Minimum turning radius: 1.2 m
- Unknown-space traversal: Disabled
- Rectangular footprint: 0.8 × 0.6 m

### Execution

Start the mock action server:

```bash
python3 mock_nav2_server.py
```

Start the waypoint mission in another terminal:

```bash
python3 nav2_commander_task.py
```

Open RViz2:

```bash
rviz2
```

Set the fixed frame to `map` and add TF and Marker displays for `/robot_footprint` and `/mission_waypoints`.

To interrupt an active mission:

```bash
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```

### Results

- All three waypoints reached successfully.
- Complete mission duration: approximately 15.07 seconds.
- Pause-to-cancellation confirmation: approximately 100.47 ms.

## Engineering Assumptions and Limitations

The project uses lightweight mock sensor streams and navigation action responses without Gazebo or URDF modeling.

The mock navigation server demonstrates waypoint execution, footprint visualization and cancellation. It does not execute the actual Nav2 planner or controller plugins.

The watchdog threshold is implemented, but an independent blocked-camera timing test has not been completed. Physical braking latency has not been measured.

## AI-Assisted Development

ChatGPT was used for implementation assistance, debugging and technical explanations. Runtime observations, debugging decisions and limitations are documented in DEBUG_LOG.md.
## Updated Official Nav2 Mock Server

The official mock server supplied on December 4
was integrated into the project.

A blocking cancellation issue was resolved using
MultiThreadedExecutor and ReentrantCallbackGroup.

### Verified Results
- Three-waypoint mission: Successful
- Pause-to-cancellation confirmation: 174.1 ms
- YAML planner, controller and footprint: Verified

### RViz Configuration
Fixed Frame: map

Add the following displays:
- Polygon: /local_costmap/published_footprint
- MarkerArray: /nav2_visual_markers
- Pose: /simulated_nav_pose

The mock server simulates navigation and does not
execute the actual Nav2 planning algorithms.
