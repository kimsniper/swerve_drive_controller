# Swerve Drive Controller

A reusable four-module swerve-drive controller for ROS 2 Control.

- Repository: https://github.com/kimsniper/swerve_drive_controller.git
- Companion AMR proof: https://github.com/kimsniper/swerve_drive_amr_ros2.git

## Features

- Converts body-frame `linear.x`, `linear.y`, and `angular.z` commands into four steering positions and four wheel velocities.
- Supports forward, reverse, lateral, diagonal, and rotational motion.
- Optimizes steering travel by reversing wheel direction when appropriate.
- Holds steering position at zero speed.
- Computes planar odometry from measured steering positions and wheel velocities.
- Publishes `nav_msgs/msg/Odometry` and optional `odom` TF.
- Stops drive commands after a configurable stale-command timeout.
- Implements ROS 2 lifecycle and realtime publishing patterns.

## Supported environment

Validated with Ubuntu 22.04, ROS 2 Humble, `ros2_control`, `ros2_controllers`, `colcon`, and `rosdep`.

## Required joint interfaces

Each drive joint requires:

- `velocity` command interface
- `velocity` state interface

Each steering joint requires:

- `position` command interface
- `position` state interface

Joint lists must use this order:

1. front left
2. front right
3. rear left
4. rear right

## Topics

Assuming the controller name is `swerve_drive_controller`:

| Direction | Topic | Type |
|---|---|---|
| Input | `/swerve_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` |
| Output | `/swerve_drive_controller/odom` | `nav_msgs/msg/Odometry` |
| Output | `/tf` | `tf2_msgs/msg/TFMessage` |

The command timestamp is used for stale-command detection. Use a clock compatible with the controller clock.

## Parameters

| Parameter | Description |
|---|---|
| `drive_joint_names` | Exactly four drive joints in module order |
| `steering_joint_names` | Exactly four steering joints in module order |
| `wheelbase` | Front-to-rear module-center distance in metres |
| `wheel_track` | Left-to-right module-center distance in metres |
| `wheel_radius` | Effective wheel radius in metres |
| `cmd_vel_timeout` | Stale-command timeout in seconds; `0.0` disables timeout |
| `odom_frame_id` | Odometry parent frame, default `odom` |
| `base_frame_id` | Robot base child frame |
| `enable_odom_tf` | Enable odometry TF publication |
| `publish_rate` | Odometry and TF rate in hertz |
| `pose_covariance_diagonal` | Six pose covariance diagonal values |
| `twist_covariance_diagonal` | Six twist covariance diagonal values |

Geometry values must be greater than zero and must match the simulated or physical robot.

## Environment setup

Install ROS 2 Humble on Ubuntu 22.04, then install the required tools:

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-humble-generate-parameter-library \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers
```

Initialize `rosdep` once:

```bash
sudo rosdep init
rosdep update
```

If `rosdep` is already initialized, run only `rosdep update`.

## Clone and build

```bash
mkdir -p ~/swerve_drive_amr_ws/src
cd ~/swerve_drive_amr_ws/src
git clone https://github.com/kimsniper/swerve_drive_controller.git

cd ~/swerve_drive_amr_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-select swerve_drive_controller --symlink-install
source install/setup.bash
```

## Controller configuration

Example:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    swerve_drive_controller:
      type: swerve_drive_controller/SwerveDriveController

swerve_drive_controller:
  ros__parameters:
    drive_joint_names:
      - front_left_drive_joint
      - front_right_drive_joint
      - rear_left_drive_joint
      - rear_right_drive_joint
    steering_joint_names:
      - front_left_steering_joint
      - front_right_steering_joint
      - rear_left_steering_joint
      - rear_right_steering_joint
    wheelbase: 0.60
    wheel_track: 0.50
    wheel_radius: 0.10
    cmd_vel_timeout: 0.5
    odom_frame_id: odom
    base_frame_id: base_footprint
    enable_odom_tf: true
    publish_rate: 50.0
    pose_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
    twist_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
```

## URDF integration

The robot must expose matching interfaces through `ros2_control`:

```xml
<joint name="front_left_drive_joint">
  <command_interface name="velocity"/>
  <state_interface name="velocity"/>
</joint>
<joint name="front_left_steering_joint">
  <command_interface name="position"/>
  <state_interface name="position"/>
</joint>
```

Repeat for all four modules. Hardware may expose additional state interfaces, but the required interfaces must be available.

## Load the controller

After Controller Manager and the robot hardware are running:

```bash
ros2 run controller_manager spawner joint_state_broadcaster \
  --controller-manager /controller_manager
ros2 run controller_manager spawner swerve_drive_controller \
  --controller-manager /controller_manager
ros2 control list_controllers
```

## Send commands

Forward command:

```bash
ros2 topic pub --rate 20 \
  /swerve_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_footprint}, twist: {linear: {x: 0.20, y: 0.00, z: 0.00}, angular: {x: 0.00, y: 0.00, z: 0.00}}}"
```

Lateral command:

```bash
ros2 topic pub --rate 20 \
  /swerve_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_footprint}, twist: {linear: {x: 0.00, y: 0.20, z: 0.00}, angular: {x: 0.00, y: 0.00, z: 0.00}}}"
```

Rotation command:

```bash
ros2 topic pub --rate 20 \
  /swerve_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_footprint}, twist: {linear: {x: 0.00, y: 0.00, z: 0.00}, angular: {x: 0.00, y: 0.00, z: 0.50}}}"
```

Stop the publisher with `Ctrl+C`. The timeout stops drive motion when fresh commands cease.

## Inspect output

```bash
ros2 topic echo /swerve_drive_controller/odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

Set `enable_odom_tf: false` if another node owns the same odometry transform.

## Testing

```bash
cd ~/swerve_drive_amr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select swerve_drive_controller --event-handlers console_direct+
colcon test-result --test-result-base build/swerve_drive_controller/test_results --verbose
```

The suite covers geometry validation, forward/lateral/diagonal/rotational kinematics, steering optimization, odometry, lifecycle behavior, interface selection, command timeout, and plugin loading.

## Hardware integration checklist

1. Measure wheelbase, wheel track, and effective wheel radius.
2. Calibrate steering zero so zero radians points each wheel along positive robot X.
3. Confirm positive drive velocity moves each wheel forward.
4. Confirm steering signs and joint axes.
5. Verify encoder units and update rates.
6. Verify command timestamps and timeout behavior.
7. Ensure only one node publishes the odometry TF.
8. Qualify slip, backlash, saturation, and long-duration odometry before autonomous use.

## Validation status

The controller has been simulation-validated for forward, lateral, rotational, and combined motion, measured odometry, stale-command stopping, online SLAM, holonomic Nav2, and successful `NavigateToPose` in the companion AMR proof.

Physical hardware qualification remains robot-specific.

## License

Apache License 2.0. See `LICENSE`.
