# Autonomous Obstacle-Avoidance & 3D Mapping Drone (PX4 + ROS 2)

An end-to-end autonomous quadcopter navigation and 3D mapping system built with **PX4 Autopilot (v1.15)**, **ROS 2 Humble**, **uXRCE-DDS**, **Intel RealSense D435i**, and **Raspberry Pi 4**. The drone navigates unknown obstacle environments without pre-loaded maps or GPS waypoints—combining narrow-FOV reactive obstacle avoidance, real-time 2D occupancy grid & A\* path planning, volumetric 3D point-cloud mapping, and optional indoor RGB-D Visual-Inertial Odometry (VIO) in a single sim-to-real codebase running identically across Gazebo SITL and a physical **F330 + Pixhawk 6C Mini** airframe.

https://youtu.be/yzBC7fkgCo0?si=vKjJUC_DTfNWxfow

---

## System Architecture

```mermaid
flowchart LR
    D435[RealSense D435i] -->|/depth/image_rect_raw| DEPTH[offboard_depth]
    D435 -.->|optional RGB-D + IMU| VIO["imu_filter + rgbd_odometry"]
    VIO -.->|/odom FLU| V2P[vio_to_px4]
    V2P -.->|/fmu/in/vehicle_visual_odometry FRD| PX4["PX4 Autopilot (uXRCE-DDS)"]
    PX4 -->|/fmu/out/local_pos & attitude| DEPTH
    PX4 -->|/fmu/out/local_pos & attitude| RVIZ_B[px4_to_rviz]
    DEPTH -->|/fmu/in/trajectory_setpoint| PX4
    DEPTH -->|/map & /drone/obstacle_map| GCS["GCS Laptop (RViz2)"]
    RVIZ_B -->|TF map->base_link & /drone/pose| GCS
    GCS -->|/goal_pose 2D Goal| DEPTH
```

### Pipeline Overview

1. **Depth Perception & 3D Volumetric Mapping (`drone_control/offboard_depth.py`)**
   - Projects depth frames (`424x240 @ 15 FPS` on Raspberry Pi 4) from the camera optical frame directly to the PX4 body FRD frame with attitude-stabilized horizon alignment.
   - Publishes live 3D obstacle point clouds (`/drone/obstacle_points`) alongside a voxel-filtered persistent background map (`/drone/obstacle_map`, `0.10 m` voxel, up to 40k FIFO points) with live camera-frustum clearing (`_clear_current_fov_from_map`) to eliminate dynamic ghost trails.
   - Tracks overhead structures (ceilings, beams, overhangs) in `overhead_cells` and enforces a software altitude ceiling (`max_altitude`, `ceiling_clearance = 0.7 m`) on all published trajectory setpoints.
2. **Narrow-FOV Reactive Avoidance & A\* Interactive Navigation (`offboard_depth.py`, `offboard_waypoint.py`)**
   - **Reactive Gap Following**: Adapted from a 360° 2D LiDAR baseline (`offboard_waypoint.py`) to an 86° HFOV depth camera (`offboard_depth.py`) using a half-offset yaw rule (`yaw = target_bearing + offset / 2`), observed-direction gating (yaw-scan before entering unseen space), 3-second NED world-frame obstacle memory, and breadcrumb backtracking when boxed in.
   - **2D Occupancy Grid & A\* Planner (`GridMapPlanner`)**: Builds a real-time `nav_msgs/OccupancyGrid` (`/map`, `0.2 m` resolution, `30 m × 30 m`, `0.45 m` obstacle inflation separating raw walls `100` from safety margins `55`) and plans shortest collision-free paths via 8-connected A\* with Bresenham line-of-sight smoothing for RViz2 `2D Goal Pose` (`/goal_pose`) interactive missions.
3. **Indoor VIO & Coordinate-Frame Bridges (`vio_to_px4.py`, `px4_to_rviz.py`)**
   - `vio_to_px4`: Converts `rtabmap_odom` (`rgbd_odometry` + `imu_filter_madgwick`) `/odom` estimates from ROS FLU to PX4 EKF2 `POSE_FRAME_FRD` and `VELOCITY_FRAME_BODY_FRD` (`/fmu/in/vehicle_visual_odometry`) with reset-jump detection and covariance floor clamping.
   - `px4_to_rviz`: Bridges PX4 NED/FRD telemetry to ROS 2 ENU/FLU transforms (`map -> base_link`), `/drone/pose`, `/drone/path`, and `/imu/data`, supporting VIO fallback with parallax/jump filtering and `stationary_until_armed` anti-drift gating for indoor bench validation.
4. **Companion Computer Deployment & Low-Level Hardware Utilities**
   - Distributed onboard/GCS launch architecture over Wi-Fi (`ROS_DOMAIN_ID=13`): headless Raspberry Pi 4 (`real_drone.launch.py`, `run_real.sh`) streaming 3D/2D maps to a laptop Ground Control Station (`gcs_view.launch.py`, lightweight RViz2 point rendering).
   - `switch_usb_to_dds.py`: Dependency-free Python utility (standard library only) that speaks raw MAVLink v1 `SERIAL_CONTROL` over `/dev/ttyACM0` to switch Pixhawk USB-C ports into `uxrce_dds_client` mode automatically and verifies HDLC (`0x7E`) frames.
   - `reset_realsense.py`: Linux `usbdevfs` ioctl recovery tool that bypasses locked UVC control pipes (`index: 768`, `errno: 11`) by issuing the Intel D4 ASIC `HWRST` (`0x20`) command directly over the vendor-specific HWMonitor Bulk endpoint (Interface 4).
5. **Simulation & Self-Verification (`worlds/my.world`, `models/rplidar/`, `test_system.py`)**
   - Custom 5-segment obstacle course world and ROS 2-compatible `rplidar` Gazebo model for head-to-head LiDAR vs. depth-camera evaluation, plus an offline verification script (`test_system.py`) testing `GridMapPlanner`, A\*, QoS policies, altitude safety clamps, and `VioToPx4` frame transforms without hardware.

---

## Sensor Transition & Simulation Results

To match the payload constraints of the physical F330 quadcopter, perception was migrated from a 360° 2D LiDAR to a forward-facing 86° HFOV depth camera without degrading obstacle clearance:

| Feature | 2D LiDAR (`offboard_waypoint.py`) | Depth Camera (`offboard_depth.py`) |
| :--- | :--- | :--- |
| Field of View | 360° planar scan | 86° HFOV × 58° VFOV |
| Steering Range | ±90° | ±75° (via half-offset yaw rule) |
| Unseen Sectors | None | 3 s NED world-frame obstacle memory + yaw scan |
| Dead-End Recovery | Back off opposite nearest obstacle | Breadcrumb trail backtracking |
| 5-Segment Course Time | 92.9 s | 116.5 s (avg `0.62 m/s`) |

### 5-Segment Autonomous Course Benchmark (`mission:=course`, Depth Camera)

| Segment | Obstacle Layout | Maneuver | Surface Clearance |
| :--- | :--- | :--- | :--- |
| 1 | Red cylindrical pillar | Orbit | `0.99 m` |
| 2 | 3 staggered slalom walls | Reactive avoid | `0.94 / 0.94 / 1.19 m` |
| 3 | Dual pillars (`3.0 m` gap) | Gap following | `1.62 / 1.37 m` |
| 4 | Narrow straight corridor | Corridor centering | `1.42 / 1.33 m` |
| 5 | U-shaped dead-end pocket | Direct entry & land | `1.20 – 1.39 m` |

Overall minimum surface clearance was **`0.94 m`** (`0.66 m` effective margin beyond the `0.28 m` rotor radius) with zero stalls exceeding 3 seconds.

---

## Hardware Configuration

| Component | Model / Spec | Role & Interface |
| :--- | :--- | :--- |
| Airframe | F330 (330 mm Quadcopter) | Compact indoor/outdoor test platform |
| Flight Controller (FCU) | Pixhawk 6C Mini (PX4 v1.15.4) | EKF2 state estimation & attitude/trajectory control via uXRCE-DDS (`921600` baud, TELEM2 / USB-C) |
| Companion Computer | Raspberry Pi 4 Model B (Ubuntu 22.04 ARM64) | Onboard ROS 2 Humble perception, mapping, planning, and offboard control |
| Depth & IMU Sensor | Intel RealSense D435i | Forward horizontal (`0°`, `+10 cm` X offset), `424x240 @ 15 FPS` depth + optional RGB-D VIO |
| Ground Control Station | Ubuntu 22.04 Laptop | Remote RViz2 3D/2D map visualization & `2D Goal Pose` dispatch over Wi-Fi (`ROS_DOMAIN_ID=13`) |

---

## Tech Stack

- **Flight Stack & Middleware**: PX4 Autopilot (`v1.15.4`), ROS 2 Humble (`rclpy`, `ament_python`), `Micro-XRCE-DDS-Agent` (`v2.4.3`), `px4_msgs`
- **Language & Math**: Python 3, NumPy, Bash
- **Perception, Mapping & VIO**: Intel RealSense (`realsense2_camera`), `rtabmap_odom`, `rtabmap_slam`, `imu_filter_madgwick`, custom 2D OccupancyGrid + A\* + 3D Voxel PointCloud2
- **Simulation & Visualization**: Gazebo Classic 11 / Gazebo Sim (`ros_gz_bridge`), RViz2, `tf2_ros`
- **Hardware Protocols**: uXRCE-DDS (HDLC over UART/USB-C), Raw MAVLink v1 (`SERIAL_CONTROL`), Linux `usbdevfs` ioctl (RealSense D4 ASIC `HWRST`)

---

## Repository Structure

```text
autodrone/
├── README.md
├── docs/
│   └── PI_DEPLOY_GUIDE.md
├── px4_ros2_ws/
│   └── src/
│       └── drone_control/
│           ├── drone_control/
│           │   ├── offboard_depth.py       # Depth avoidance, 3D voxel map, 2D OccupancyGrid & A* planner
│           │   ├── offboard_waypoint.py    # 2D LiDAR gap-following & orbit baseline
│           │   ├── px4_to_rviz.py          # PX4 NED/FRD <-> ROS 2 ENU/FLU TF, pose, path & VIO bridge
│           │   └── vio_to_px4.py           # RTAB-Map RGB-D VIO (FLU) -> PX4 EKF2 (FRD) bridge
│           ├── launch/
│           │   ├── real_drone.launch.py    # Onboard Raspberry Pi 4 stack (D435i + optional VIO + offboard)
│           │   ├── gcs_view.launch.py      # Remote GCS laptop RViz2 visualization
│           │   ├── sim_interactive.launch.py # Gazebo SITL interactive mapping & 2D Goal Pose flight
│           │   └── bringup.launch.py       # Simulation bridge + RViz2 + waypoint mission
│           ├── rviz/
│           │   └── drone.rviz              # Lightweight 3D point cloud & occupancy map configuration
│           ├── package.xml
│           └── setup.py
├── models/
│   └── rplidar/                            # ROS 2-compatible Gazebo LiDAR sensor model
├── worlds/
│   ├── my.world                            # 5-segment autonomous obstacle course
│   └── clean_world.sh
├── panes/                                  # Optional 4-pane Terminator simulation workspace scripts
├── run_sim.sh                              # Launch PX4 SITL + Gazebo + MicroXRCEAgent
├── run_real.sh                             # Launch onboard Raspberry Pi 4 flight stack
├── switch_usb_to_dds.py                    # Dependency-free Pixhawk USB-C -> uXRCE-DDS auto-switcher
├── reset_realsense.py                      # Linux usbdevfs HWRST recovery for D435i UVC lockups
├── setup_env.sh                            # ROS 2 / PX4 / Gazebo environment setup
├── setup_sudo.sh                           # Host simulation dependencies installer
├── setup_pi.sh                             # ARM64 Raspberry Pi 4 provisioning & native build script
├── build_all.sh                            # Full build script (Agent, PX4 SITL, ROS 2 workspace)
├── pack_for_pi.sh                          # Source-only deployment tarball packer for Raspberry Pi
├── sync_pi.sh                              # Fast SSH incremental code sync to Raspberry Pi
└── test_system.py                          # Offline unit & integration self-test suite
```

---

## Getting Started

### Prerequisites

- Ubuntu 22.04 with **ROS 2 Humble** (`ros-humble-desktop`) and `ros-dev-tools` (`colcon`)
- Third-party repositories cloned alongside the project (excluded from version control via `.gitignore`):
  ```bash
  git clone --recursive -b v1.15.4 https://github.com/PX4/PX4-Autopilot.git
  git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
  git clone -b release/1.15 https://github.com/PX4/px4_msgs.git px4_ros2_ws/src/px4_msgs
  git clone -b release/1.15 https://github.com/PX4/px4_ros_com.git px4_ros2_ws/src/px4_ros_com
  ```

### Build

```bash
source setup_env.sh
cd px4_ros2_ws
colcon build --symlink-install
source install/setup.bash
```

*(For full first-time simulation setup including PX4 SITL and Micro-XRCE-DDS-Agent, run `bash setup_sudo.sh` followed by `bash build_all.sh`.)*

### Run

1. **Offline Self-Verification** (no simulator or hardware required):
   ```bash
   source setup_env.sh
   python3 test_system.py
   ```
2. **Gazebo SITL — Interactive 3D Mapping & A\* Navigation**:
   ```bash
   # Terminal 1: PX4 SITL + Gazebo + uXRCE-DDS Agent
   bash run_sim.sh x500_depth

   # Terminal 2: ROS 2 bridge, offboard planner & RViz2 (click '2D Goal Pose' to fly)
   source setup_env.sh
   ros2 launch drone_control sim_interactive.launch.py
   ```
3. **Gazebo SITL — 5-Segment Autonomous Obstacle Course**:
   ```bash
   source setup_env.sh
   ros2 run drone_control offboard_depth --ros-args -p mission:=course
   ```
4. **Physical Hardware (Raspberry Pi 4 + Pixhawk 6C Mini + RealSense D435i)** (see [`docs/PI_DEPLOY_GUIDE.md`](docs/PI_DEPLOY_GUIDE.md) for QGroundControl parameters and ARM64 setup):
   ```bash
   # Onboard Raspberry Pi 4:
   bash run_real.sh /dev/ttyUSB0 921600 interactive

   # Ground Control Station laptop (same Wi-Fi, ROS_DOMAIN_ID=13):
   source setup_env.sh
   ros2 launch drone_control gcs_view.launch.py
   ```

---

## Project Context & Contributions

This repository is a standalone portfolio archive of a collaborative autonomous drone project ([hyun1017/AutoDrone_2026](https://github.com/hyun1017/AutoDrone_2026)). Key personal contributions include:

- Designing and implementing the **2D OccupancyGrid & A\* path-planning module (`GridMapPlanner`)** with obstacle inflation, Bresenham line-of-sight smoothing, 360° initial spin mapping, and interactive RViz2 `2D Goal Pose` navigation (`offboard_depth.py`)
- Extending depth perception to **real-time 3D volumetric point-cloud mapping** with live camera-frustum clearing (`_clear_current_fov_from_map`), ground-level wall height compensation, and 3D overhead ceiling safety clamping (`overhead_cells`, `max_altitude`)
- Building the **indoor RGB-D VIO-to-PX4 EKF2 bridge** (`vio_to_px4.py`) and upgrading `px4_to_rviz.py` with dual PX4/VIO pose fusion, parallax/jump rejection, `/imu/data` forwarding, and `stationary_until_armed` anti-drift gating
- Architecting the **distributed Raspberry Pi 4 + GCS Wi-Fi deployment pipeline** (`real_drone.launch.py`, `gcs_view.launch.py`, `sim_interactive.launch.py`, `run_real.sh`, `setup_pi.sh`, `pack_for_pi.sh`, `sync_pi.sh`, `docs/PI_DEPLOY_GUIDE.md`) and lightweight RViz2 visualization (`drone.rviz`)
- Developing low-level hardware reliability utilities: dependency-free **MAVLink USB-C-to-DDS auto-switching** (`switch_usb_to_dds.py`), **RealSense D435i `usbdevfs` ASIC `HWRST` recovery** (`reset_realsense.py`), and the offline integration test suite (`test_system.py`)

### Collaborators

- **hyun1017** ([@hyun1017](https://github.com/hyun1017)) — Original repository setup and maintenance ([hyun1017/AutoDrone_2026](https://github.com/hyun1017/AutoDrone_2026))
- **leeseungmin** — ROS 2 `drone_control` package maintainer, PX4 + Gazebo Classic simulation environment (`my.world`, `models/rplidar`, `setup_sudo.sh`, `build_all.sh`, `panes/`), 5-segment obstacle course design, 2D LiDAR gap-following baseline (`offboard_waypoint.py`), and initial depth-camera reactive avoidance & RViz bridge (`offboard_depth.py`, `px4_to_rviz.py`)
