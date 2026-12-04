# Debug and AI Prompt Log

**Candidate:** Akshita Rajesh Sharma  
**AI Tool:** OpenAI ChatGPT

## 1. AI-Assisted Workflow

ChatGPT was used to understand the assignment, develop the ROS 2 nodes, configure the EKF and Nav2 parameters, and troubleshoot runtime issues.

Representative prompt summaries:

- Diagnose the EKF configuration and missing TF transforms.
- Implement OpenCV target tracking with steering damping and velocity limits.
- Implement manual override and a 0.5-second watchdog.
- Configure Nav2 for an Ackermann-steered rectangular vehicle.
- Implement waypoint navigation and immediate task cancellation.
- Diagnose unexpected runtime behavior using terminal outputs.

These are summaries of the prompts rather than verbatim transcripts.

## 2. Module A: Localization Debugging

### Issue 1: Missing IMU Transform

The IMU frame was not connected to the complete robot TF hierarchy.

**Fix:** Added a static transform between base_link and imu_link.

**Verification:** The following connected hierarchy was observed:

odom → base_footprint → base_link → imu_link

No exact initial EKF terminal warning was captured. Therefore, no warning message has been fabricated.

### Issue 2: Sensor Fusion Configuration

The original sensor timeout was 0.01 seconds, which was shorter than the mock sensor publishing interval of approximately 0.05 seconds.

**Fix:** Increased the timeout to 0.2 seconds and revised the selected sensor fusion variables.

### Issue 3: Reduced EKF Publishing Frequency

After intermediate configuration changes, the filtered odometry publishing frequency dropped to approximately 19.999 Hz.

An AI-suggested attempt using predict_to_current_time alone did not resolve the issue.

The final configuration included:

```yaml
predict_to_current_time: true
permit_corrected_publication: true
```

The measured output was:

```text
average rate: 29.996
min: 0.033s max: 0.034s std dev: 0.00029s window: 185
```

The combined configuration restored approximately 30 Hz. The individual contribution of each parameter was not independently isolated.

## 3. Module B: Vision Controller Debugging

### Issue 1: OpenCV Window Freezing

The initial AI-assisted implementation caused the OpenCV window to become unresponsive after the video ended.

**Cause:** The end-of-stream execution path did not adequately handle OpenCV GUI events.

**Fix:** Revised the end-of-stream handling and window cleanup.

### Issue 2: ROS Context Shutdown

The initial shutdown implementation attempted to publish a stop command after the ROS context had become invalid.

Observed error:

```text
rclpy._rclpy_pybind11.RCLError:
Failed to publish: publisher's context is invalid
```

A signal-handling change was proposed to ensure that the stop command is published before ROS shutdown. Final clean-shutdown verification was not explicitly recorded.

### Issue 3: Missing Video File

The video file was initially missing from the working directory. This was a local setup mistake, not an AI-generated error.

The issue was resolved by placing the supplied video in the project directory.

### Safety Verification

The following runtime messages were observed:

```text
Manual override ACTIVE: Robot stopped
Manual override released
Video stream ended: Robot stopped
Watchdog: No frames for 0.5 seconds
```

The /cmd_vel topic was monitored to verify non-zero movement commands during tracking and zero velocity during manual override and after video termination.

The separate blocked-camera timing test remains unverified.

## 4. Module C: Navigation Debugging

The provided mock navigation server file was empty in the local project.

A custom mock action server was implemented to support waypoint execution, cancellation, TF publication and RViz2 marker visualization.

### Cancellation Test

```text
Starting three-waypoint mission
Following 3 goals....
Pause received: Aborting navigation mission
Canceling current task.
Cancellation requested
Mission cancelled successfully
```

The measured time between receiving the pause command and cancellation confirmation was approximately 100.47 ms.

### Complete Mission Test

```text
Moving towards waypoint 1
Waypoint 1 reached
Moving towards waypoint 2
Waypoint 2 reached
Moving towards waypoint 3
Waypoint 3 reached
All three waypoints reached
Mission completed successfully
```

Total mission duration: approximately 15.07 seconds.

The mock server validates action-level behavior and visualization rather than actual Nav2 path planning.

## 5. Conclusion

AI-generated suggestions were evaluated through runtime execution, terminal monitoring and RViz2 visualization rather than accepted without verification.

The main functional tests succeeded. Unverified behavior and implementation limitations have been explicitly documented to distinguish observed results from expected behavior.
## Official Mock Nav2 Server Debugging

Date: December 4, 2026

### Issue
The newly supplied official server failed to cancel
an active navigation mission.

### AI-assisted Diagnosis
AI identified a potential blocking execution issue
caused by time.sleep() and the single-threaded executor.

### Before Fix
- Pause command received successfully.
- Mission continued for approximately 5.94 seconds.
- Mission completed instead of being cancelled.

### Fix
- Added MultiThreadedExecutor with four threads.
- Added ReentrantCallbackGroup to the ActionServer.

### After Fix
Pause received: 1796378882.496846759
Cancellation confirmed: 1796378882.670945333

Measured cancellation latency: 174.1 ms.

### Verification
Mission cancelled successfully.
The result confirms simulated action cancellation,
not physical robot braking performance.
