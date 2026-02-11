# OpenManipulator-X Variable Cartesian Impedance Controller (ROS2)

A ROS2 Humble controller package implementing variable Cartesian impedance control with time-varying stiffness profiles for ROBOTIS OpenManipulator-X. Supports both single-arm and dual-arm configurations.

## Features

- **Cartesian Impedance Control**: Full 6-DOF impedance control with independent translational and rotational stiffness/damping
- **Time-Varying Stiffness**: Load and interpolate stiffness profiles along trajectory paths
- **Dual-Arm Support**: Independent trajectories and stiffness profiles for dual-arm setups
- **Safety Features**: Stiffness rate limiting to prevent sudden changes
- **Runtime Updates**: Update stiffness profiles via ROS2 parameters or topics
- **Data Logging**: Built-in CSV logger for experiment analysis

## Control Architecture

The controller implements the following impedance control law:

```
τ = τ_gravity + J^T * (K * x_error + D * ẋ_error)
```

Where:
- `τ_gravity`: Gravity compensation torques (KDL-based)
- `J^T`: Jacobian transpose
- `K`: Cartesian stiffness matrix (diagonal, time-varying)
- `D`: Cartesian damping matrix (diagonal, time-varying)
- `x_error`: Pose error between desired and actual Cartesian pose

## State Machine

The controller follows a cyclic trajectory:

```
HOMING → MOVE_FORWARD → WAIT_AT_END → MOVE_RETURN → WAIT_AT_START → (repeat)
```

- **HOMING**: Smooth motion from current pose to `start_position`
- **MOVE_FORWARD**: Interpolated motion from start to end with profile-based stiffness
- **WAIT_AT_END**: Hold at end position with homing stiffness
- **MOVE_RETURN**: Return motion with profile-based stiffness (reversed)
- **WAIT_AT_START**: Hold at start position before next cycle

## Installation

### Prerequisites

- ROS2 Humble
- `ros2_control` and `ros2_controllers`
- KDL (`orocos_kdl`, `kdl_parser`)
- Eigen3
- `tf2_kdl`, `tf2_eigen`

### Build

```bash
# Clone into your workspace
cd ~/ros2_ws/src
git clone https://github.com/IntrovertInDisguise/RobotisOM-X-Cartesian-impedance-tracking-ROS2.git omx_variable_stiffness_controller

# Install dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# Build
colcon build --packages-select omx_variable_stiffness_controller --symlink-install
source install/setup.bash
```

## Usage

### Single Robot (Hardware)

```bash
ros2 launch omx_variable_stiffness_controller variable_stiffness_control.launch.py
```

### Single Robot with Stiffness Profile

```bash
ros2 launch omx_variable_stiffness_controller variable_stiffness_control.launch.py \
    csv_file:=$(ros2 pkg prefix omx_variable_stiffness_controller)/share/omx_variable_stiffness_controller/config/stiffness_profile.csv
```

### Dual-Arm Hardware

```bash
ros2 launch omx_variable_stiffness_controller dual_hardware_variable_stiffness.launch.py \
    robot1_port:=/dev/ttyUSB0 \
    robot2_port:=/dev/ttyUSB1
```

### Dual-Arm with Independent Profiles

```bash
ros2 launch omx_variable_stiffness_controller dual_hardware_variable_stiffness.launch.py \
    robot1_csv_file:=$(ros2 pkg prefix omx_variable_stiffness_controller)/share/omx_variable_stiffness_controller/config/robot1_stiffness_profile.csv \
    robot2_csv_file:=$(ros2 pkg prefix omx_variable_stiffness_controller)/share/omx_variable_stiffness_controller/config/robot2_stiffness_profile.csv \
    enable_logger:=true
```

### Dual-Arm Gazebo Simulation

```bash
ros2 launch omx_variable_stiffness_controller dual_gazebo_variable_stiffness.launch.py
```

## Configuration

### Controller Parameters

Edit `config/variable_stiffness_controller.yaml` (or robot-specific configs):

```yaml
variable_stiffness_controller:
  ros__parameters:
    # Joint configuration
    joints: [joint1, joint2, joint3, joint4]
    root_link: world
    tip_link: link5
    
    # Torque scaling (for Dynamixel current mode)
    torque_scale: 200.0
    
    # Trajectory timing
    homing_duration: 5.0      # seconds
    move_duration: 10.0       # seconds
    wait_duration: 2.0        # seconds
    max_rise_rate: 100.0      # N/m/s (stiffness rate limit)
    
    # Cartesian waypoints [x, y, z] in meters
    start_position: [0.20, 0.0, 0.15]
    end_position: [0.25, 0.0, 0.15]
    target_orientation: [0.0, 0.0, 0.0]  # RPY radians
    
    # Stiffness parameters (N/m or Nm/rad)
    stiffness_homing: [200.0, 200.0, 200.0]
    stiffness_rot: [50.0, 50.0, 50.0]
    
    # Damping parameters (Ns/m or Nms/rad)
    damping_rot: [5.0, 5.0, 5.0]
    damping_default: [20.0, 20.0, 20.0]
```

### Stiffness Profile CSV Format

Create CSV files to define time-varying stiffness:

```csv
s,Kx,Ky,Kz,Dx,Dy,Dz
0.0,200.0,200.0,200.0,20.0,20.0,20.0
0.5,100.0,100.0,100.0,10.0,10.0,10.0
1.0,200.0,200.0,200.0,20.0,20.0,20.0
```

- `s`: Progress along trajectory (0.0 = start, 1.0 = end)
- `Kx, Ky, Kz`: Translational stiffness (N/m)
- `Dx, Dy, Dz`: Translational damping (Ns/m)

Example profiles included:
- `stiffness_profile.csv` - Isotropic symmetric profile
- `stiffness_aniso.csv` - Anisotropic (direction-dependent) profile
- `robot1_stiffness_profile.csv` - Higher stiffness for precision
- `robot2_stiffness_profile.csv` - Lower stiffness for compliance

## Published Topics

The controller publishes (under `~/` namespace):

| Topic | Type | Description |
|-------|------|-------------|
| `cartesian_pose_actual` | `geometry_msgs/Pose` | Current end-effector pose |
| `cartesian_pose_desired` | `geometry_msgs/Pose` | Desired end-effector pose |
| `stiffness_state` | `std_msgs/Float64MultiArray` | Current K and D values (12 elements) |
| `torque_values` | `std_msgs/Float64MultiArray` | Commanded joint torques |
| `end_effector_position` | `geometry_msgs/Point` | EE position |
| `end_effector_orientation` | `geometry_msgs/Vector3` | EE orientation (RPY) |
| `end_effector_velocities` | `std_msgs/Float64MultiArray` | EE Cartesian velocities (6D) |
| `joint_velocities` | `std_msgs/Float64MultiArray` | Joint velocities |
| `jacobian_values` | `std_msgs/Float64MultiArray` | Flattened Jacobian matrix |

## Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `stiffness_profile_update` | `std_msgs/Float64MultiArray` | Runtime profile updates |

## File Structure

```
omx_variable_stiffness_controller/
├── CMakeLists.txt
├── package.xml
├── plugin.xml
├── config/
│   ├── variable_stiffness_controller.yaml    # Single robot config
│   ├── robot1_variable_stiffness.yaml        # Dual-arm robot1 config
│   ├── robot2_variable_stiffness.yaml        # Dual-arm robot2 config
│   ├── stiffness_profile.csv                 # Example isotropic profile
│   ├── stiffness_aniso.csv                   # Example anisotropic profile
│   ├── robot1_stiffness_profile.csv          # Robot1 profile
│   └── robot2_stiffness_profile.csv          # Robot2 profile
├── include/omx_variable_stiffness_controller/
│   └── omx_variable_stiffness_controller.hpp
├── src/
│   └── omx_variable_stiffness_controller.cpp
├── launch/
│   ├── variable_stiffness_control.launch.py
│   ├── dual_hardware_variable_stiffness.launch.py
│   └── dual_gazebo_variable_stiffness.launch.py
└── scripts/
    ├── load_stiffness.py                     # CSV profile loader
    └── logger.py                             # Data logger
```

## Integration with omx_ros2 Dual-Arm Setup

This controller is designed to work with the [omx_ros2](https://github.com/IntrovertInDisguise/omx-ros2-gravity-comp) dual-arm gravity compensation workspace. Ensure you have:

1. `open_manipulator_x_description` package with URDF
2. `dynamixel_hardware_interface` for servo communication
3. Properly configured `ros2_control` hardware interface

## License

Apache-2.0

## Author

Vignesh Ramakrishnan (vigneshramakrishnan@iitgn.ac.in)
