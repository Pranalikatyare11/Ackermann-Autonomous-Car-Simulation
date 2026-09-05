# Ackermann Autonomous Car Simulation Stack

![Simulation Overview](docs/images/simulation_overview.png)

A comprehensive ROS 2 autonomous navigation and simulation framework for an **Ackermann-steering autonomous vehicle** (`DasAutonomeAuto`). This repository provides complete end-to-end capabilities including robot modeling (URDF/Xacro), 3D LiDAR point cloud simulation, ZED2 camera integration, path smoothing via 1D Cubic Splines, trajectory tracking using a Stanley Controller with dynamic lookahead distance, and waypoint creation/loading utilities.

---

## 🌟 Key Features

- **Realistic Ackermann Vehicle Dynamics**: Full robot model (`DasAutonomeAuto`) featuring 4-wheel Ackermann kinematics, steering joints, and Gazebo ROS 2 drive plugins.
- **Advanced Sensor Suite Simulation**:
  - **3D Velodyne / Ouster LiDAR**: Real-time point cloud generation (`/points_raw`) via custom C++ Gazebo plugins (`velodyne_gazebo_plugins`).
  - **ZED2 Stereo Camera**: Realistic image feed simulation (`/zed2/left/image_raw`).
  - **IMU & Wheel Odometry**: IMU sensor telemetry (`/imu`) and high-frequency vehicle odometry (`/odom`).
- **Autonomous Trajectory Tracking (Stanley Controller)**:
  - **Cubic Spline Trajectory Smoothing**: Interpolates discrete waypoints into continuous curves using C++ 1D cubic splines.
  - **Dynamic Lookahead Distance**: Adaptively scales lookahead distance based on current vehicle velocity.
  - **Cross-Track & Heading Error Control**: Real-time steering angle adjustment via Stanley control law to follow reference paths accurately.
- **Waypoint Creation & Execution Tools**:
  - **`waypoints_niagara_creator`**: Log vehicle poses, odometry, and target velocity profiles directly to CSV format.
  - **`waypoints_niagara_loader`**: Read trajectory CSV files, convert yaw angles to quaternions, and broadcast path markers and speed profiles to RViz and the control stack.

---

## 📁 Repository Architecture

The project consists of 5 modular ROS 2 packages:

```
Ackermann-Autonomous-Car-Simulation/
├── niagara_model/               # Robot URDF/Xacro, meshes, RViz configs, Gazebo worlds
├── velodyne_gazebo_plugins/     # C++ Gazebo ROS 2 plugin for 3D Velodyne LiDAR
├── waypoints_calculations/      # Stanley Controller & Cubic Spline trajectory calculations
├── waypoints_niagara_creator/   # Trajectory logger (saves odometry to CSV)
├── waypoints_niagara_loader/    # Trajectory loader (publishes CSV waypoints to ROS 2)
└── docs/
    └── images/
        └── simulation_overview.png      # RViz & Gazebo simulation preview screenshot
```

### Package Details

| Package Name | Description | Key Executables / Launch Files |
| :--- | :--- | :--- |
| **`niagara_model`** | Vehicle description, 3D meshes (base link, wheels, sensors), Gazebo world environments, and RViz presets. | `display.launch.py`<br>`display_gui.launch.py` |
| **`velodyne_gazebo_plugins`** | Gazebo plugin compiling `libgazebo_ros_velodyne_laser.so` for 3D point cloud generation. | `GazeboRosVelodyneLaser` |
| **`waypoints_calculations`** | Implements Stanley Control algorithm, dynamic lookahead, cross-track error computation, and publishes velocity/steering commands (`/cmd_vel`). | `calculation.launch.py`<br>`waypoints_calculations` |
| **`waypoints_niagara_creator`** | Records path waypoints (x, y, z, yaw, velocity) into CSV format. | `waypoints.launch.py`<br>`WaypointsCreator` |
| **`waypoints_niagara_loader`** | Loads CSV waypoint trajectories and publishes marker arrays and speed limits. | `waypointsLoader.launch.py`<br>`WaypointsLoader` |

---

## 🛠️ Prerequisites & Dependencies

### Operating System & ROS Environment
- **Linux OS**: Ubuntu 22.04 LTS (Jammy) / 20.04 LTS (Focal)
- **ROS 2 Version**: Humble / Foxy / Iron
- **Gazebo Simulator**: Gazebo 11 / Gazebo Classic

### System Packages
Install the required ROS 2 dependencies:

```bash
sudo apt update
sudo apt install -y \
  ros-${ROS_DISTRO}-gazebo-ros-pkgs \
  ros-${ROS_DISTRO}-gazebo-ros-ackermann-drive \
  ros-${ROS_DISTRO}-ackermann-msgs \
  ros-${ROS_DISTRO}-robot-state-publisher \
  ros-${ROS_DISTRO}-joint-state-publisher \
  ros-${ROS_DISTRO}-joint-state-publisher-gui \
  ros-${ROS_DISTRO}-rviz2 \
  ros-${ROS_DISTRO}-xacro \
  ros-${ROS_DISTRO}-tf2-ros \
  ros-${ROS_DISTRO}-tf2-geometry-msgs \
  libeigen3-dev
```

---

## 🚀 Building & Running

### 1. Build the Workspace

Navigate to your workspace directory and build using `colcon`:

```bash
cd ~/ackerman
colcon build --symlink-install
source install/setup.bash
```

---

### 2. Launch the Simulation Environment

Launch the Gazebo world and RViz visualization with the vehicle model:

```bash
ros2 launch niagara_model display.launch.py
```

*This will open:*
- **Gazebo**: Environment loading the `DasAutonomeAuto` utility vehicle model in a 3D environment.
- **RViz2**: Pre-configured visualization with 3D LiDAR point cloud (`/points_raw`), ZED2 camera feed, and vehicle TF tree.

To test joint movements using the GUI slider interface:

```bash
ros2 launch niagara_model display_gui.launch.py
```

---

### 3. Waypoint Loading & Visualization

To broadcast recorded waypoint trajectories and speed profiles to RViz:

```bash
ros2 launch waypoints_niagara_loader waypointsLoader.launch.py
```

---

### 4. Autonomous Control & Path Tracking

To run the Stanley path tracking controller node:

```bash
ros2 launch waypoints_calculations calculation.launch.py
```

---

### 5. Waypoint Trajectory Generation

To record a new vehicle trajectory while driving manually or running a scenario:

```bash
ros2 launch waypoints_niagara_creator waypoints.launch.py
```

---

## ⚙️ Configuration Parameters

Control parameters for the Stanley Controller can be configured in `waypoints_calculations/config/waypointsConfig.yaml`:

```yaml
waypoints_calculations:
  ros__parameters:
    lookahead_min: 2.0   # Minimum lookahead distance [m]
    lookahead_max: 5.0   # Maximum lookahead distance [m]
    mps_alpha: 1.0       # Velocity threshold minimum [m/s]
    mps_beta: 3.5        # Velocity threshold maximum [m/s]
```

---

## 📡 Key ROS 2 Topics

| Topic Name | Message Type | Description |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Linear velocity and Ackermann steering angle command |
| `/odom` | `nav_msgs/msg/Odometry` | Vehicle position and linear/angular velocity |
| `/points_raw` | `sensor_msgs/msg/PointCloud2` | 3D Velodyne LiDAR point cloud data |
| `/zed2/left/image_raw` | `sensor_msgs/msg/Image` | Front ZED2 camera image stream |
| `/waypoints_loaded` | `visualization_msgs/msg/MarkerArray` | Published visual waypoints in RViz |
| `/target_waypoint_marker` | `visualization_msgs/msg/Marker` | Current active target waypoint sphere |
| `/waypointarray_speeds` | `std_msgs/msg/Float32MultiArray` | Target speed profiles per waypoint segment |
