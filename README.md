# Autonomous Navigation Mobile Robot for Hospital Environments

**Shabaz Ahmed** · MTech Industrial Automation And Robotics major project · [Portfolio](https://shabaz1007.github.io) · [LinkedIn](https://www.linkedin.com/in/shabaz-ahmed-panther-dev)

A differential-drive mobile robot that drives itself between rooms of a simulated hospital, detecting and avoiding obstacles it has never seen before. Built with **ROS 2 Jazzy**, **Gazebo Harmonic** and **Nav2**.

![Hospital floor plan](docs/hospital_floor_plan.png)

## Highlights

- Robot designed in CAD and exported to URDF, simulated in Gazebo Harmonic with differential drive, a 2D LiDAR and a depth camera.
- 30 m × 20 m hospital world with 8 zones (reception, pharmacy, laboratory, store, Ward A, Ward B, ICU, operating room) joined by a 3 m corridor. The Gazebo world, Nav2 map and floor-plan figure are all generated from one layout file, so they always match.
- Nav2 with AMCL localisation, NavFn A* global planning, MPPI local control, a 3-D voxel costmap and a collision monitor.
- Unmapped obstacles (trolley, wheelchair, stretcher, IV stand) and walking visitors that the robot must detect with its sensors and avoid, re-routing if the corridor is blocked.
- SLAM Toolbox mode to build the map by driving around.
- One-command demo script; runs inside a Docker container on macOS.

## Results

Run in a ROS 2 Jazzy Docker container on a MacBook Air (no GPU), the robot carried out its mission autonomously: it left reception, reached the pharmacy, then drove on towards the ICU, using Nav2's recovery behaviours to get past obstacles near doors. Without a GPU, Gazebo runs slower than real time, so the robot moves in slow motion, but the full chain works: simulation → sensors → localisation → planning → obstacle avoidance → driving.

## Repository contents

This repository holds the `hospital_robot_gazebo` ROS 2 package. It works together with `hospital_robot_description`, the package with the robot's CAD meshes and URDF, which goes beside it in `src/`.

---

# Package details: hospital_robot_gazebo

Companion package to `hospital_robot_description` (the robot's CAD → URDF package).
Target: **ROS 2 Jazzy + Gazebo Harmonic** (Ubuntu 24.04 or a `ros2_dev` Docker container).

It provides:

| Part | File(s) |
|---|---|
| Hospital floor plan (30 m × 20 m, 8 rooms + corridor) | `tools/hospital_layout.py` (single source of truth) |
| Gazebo world | `worlds/hospital.sdf` |
| Nav2 occupancy map (5 cm/px) | `maps/hospital_map.pgm`, `maps/hospital_map.yaml` |
| Floor-plan figure | `docs/hospital_floor_plan.png` |
| Robot + Gazebo plugins (diff drive, 2D LiDAR, depth camera) | `urdf/hospital_robot_sim.urdf.xacro` |
| ROS ⇄ Gazebo topic bridge | `config/gz_bridge.yaml` |
| Nav2 (AMCL, NavFn A*, MPPI controller, voxel costmap, collision monitor) | `config/nav2_params.yaml`, `launch/navigation.launch.py` |
| SLAM mapping (slam_toolbox) | `config/slam_params.yaml`, `navigation.launch.py slam:=true` |
| Point-to-point missions | `scripts/hospital_mission.py` |
| Moving visitors (dynamic obstacles) | `scripts/moving_visitor.py` |

The description package is **not modified**: the xacro includes `hospital_robot.urdf` and only adds sensor frames and Gazebo plugins.

## Hospital layout

![floor plan](docs/hospital_floor_plan.png)

* The building is **centred on the origin**: x = −15…15 m, y = −10…10 m, so the Gazebo and RViz grids sit under it.
* **South wing:** Reception/lobby (robot start), Pharmacy, Laboratory, Store.
* **North wing:** Ward A, Ward B, ICU, Operating Room.
* **Main corridor** (3 m wide) joins them; doors are 1.8 m wide, the lobby opening is 5 m.
* **Grey** furniture (beds, shelves, counters, racks) is in the map.
* **Orange** obstacles (medicine trolley, wheelchair, stretcher, IV stand, a standing visitor) exist **only in Gazebo**, so the robot has to detect and avoid them.
* **Blue** visitors walk back and forth: one crosses the corridor, one walks along it.

To change the layout, edit `tools/hospital_layout.py` and run `python3 tools/generate_hospital.py`. The world, map and figure are regenerated together, so they always match.

## 1. Install dependencies (inside the Jazzy container / Ubuntu terminal)

```bash
apt-get update
apt-get install -y ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander ros-jazzy-slam-toolbox ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-teleop-twist-keyboard
```
(`ros-jazzy-ros-gz` installs Gazebo Harmonic.)

## 2. Build

Both packages go side by side in `src`:

```
/ros2_ws/src/hospital_robot_description   <- robot description (CAD meshes + URDF)
/ros2_ws/src/hospital_robot_gazebo        <- this package
```
Clone this repository into `src`:
```bash
cd /ros2_ws/src
git clone https://github.com/Shabaz1007/hospital-robot-navigation.git hospital_robot_gazebo
```
Then inside the container:
```bash
source /opt/ros/jazzy/setup.bash
cd /ros2_ws
colcon build --packages-select hospital_robot_description hospital_robot_gazebo
source install/setup.bash
```

## 3. Run

Each command runs in its own terminal (`source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash` in each).

**Terminal 1: Gazebo + robot + sensors + moving visitors**
```bash
ros2 launch hospital_robot_gazebo sim.launch.py
```

**Terminal 2: Nav2 + RViz (localises on the hospital map)**
```bash
ros2 launch hospital_robot_gazebo navigation.launch.py
```
AMCL already knows the start pose (Reception, −12.5, −6.5), so you don't need to set "2D Pose Estimate".

**Terminal 3: send the robot from place to place**
```bash
ros2 run hospital_robot_gazebo hospital_mission.py --list
ros2 run hospital_robot_gazebo hospital_mission.py pharmacy icu reception
```
You can also click **Nav2 Goal** in RViz and pick any point on the map.

### Good obstacle-avoidance demos
| Route | What it shows |
|---|---|
| `reception → ward_b` | Passes the standing visitor and the low medicine trolley (depth camera) in the corridor |
| `pharmacy → operating_room` | Walks into the crossing visitor and the visitor walking along the corridor, then squeezes past the wheelchair |
| `reception → ward_a` | Has to steer round the stretcher just inside the ward door |
| `laboratory → icu` | IV stand inside the ICU |

You can also drop extra boxes in front of the robot from the Gazebo GUI (Shapes toolbar) while it drives. In RViz, add **PointCloud2** `/depth_camera/points` and **MarkerArray** `/trajectories` (MPPI's candidate paths) to see what the robot is "thinking".

## 4. Build the map yourself with SLAM (optional)

```bash
# T1
ros2 launch hospital_robot_gazebo sim.launch.py moving_visitors:=false
# T2  (SLAM instead of AMCL + saved map)
ros2 launch hospital_robot_gazebo navigation.launch.py slam:=true
# T3  drive around (or send Nav2 goals in RViz into unexplored space)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# T4  when the map looks complete
ros2 run nav2_map_server map_saver_cli -f ~/hospital_slam_map
# later, navigate on it
ros2 launch hospital_robot_gazebo navigation.launch.py map:=$HOME/hospital_slam_map.yaml
```
Note: the SLAM map only contains what the **LiDAR** sees at 1.21 m: walls, shelves, racks, tall carts. Beds and benches are below the scan plane and do not appear. During navigation they are still avoided, because the depth camera marks them in the costmaps. The pre-built `hospital_map` includes all fixed furniture.

## How it works

```
Gazebo Harmonic ──/scan, /depth_camera/points, /odom, /tf, /clock──► ros_gz_bridge ──► ROS 2
                                                                                       │
 map_server + AMCL (map→odom) ◄── /scan                                                │
 global costmap: static map + LiDAR + depth obstacles + inflation ──► NavFn A* planner │
 local costmap (5×5 m rolling, 3-D voxel layer) ──► MPPI controller ──► cmd_vel_nav    │
 velocity_smoother ──► collision_monitor (slow/stop zones) ──► /cmd_vel ──► DiffDrive ─┘
```
* **Sensors.** The CAD LiDAR (scan plane 1.21 m) handles localisation and tall or moving obstacles such as people and IV stands. The CAD camera is simulated as a 320×240 depth camera, tilted 20° down. It catches low obstacles (trolleys, wheelchairs, beds) that the high LiDAR misses.
* **Global path** is replanned at 1 Hz (the default Nav2 behaviour tree), so a blocked corridor gives a new route.
* **MPPI** samples 1000 trajectories every 50 ms and rejects those that hit the costmap. This is the local avoidance.
* **Collision monitor** is a last safety layer. It slows to 40 % if something is within 0.65 m in front of the bumper, and stops inside 0.24 m.
* **Recoveries** (clear costmaps, spin, wait, back up) run if the robot gets stuck.

## Robot parameters used (from the URDF)
wheel radius 0.125 m · wheel separation 0.54 m · footprint 0.61 × 0.60 m (polygon ±0.31 m) · max speed 0.5 m/s, 1.5 rad/s.

## Troubleshooting
* **Robot invisible / meshes missing in Gazebo:** `sim.launch.py` adds `install/share` to `GZ_SIM_RESOURCE_PATH`. Make sure the description package folder is named `hospital_robot_description` and both packages were built.
* **Gazebo very slow (Docker on Mac / no GPU):** run `sim.launch.py headless:=true` and use RViz only. Or lower `batch_size` in `nav2_params.yaml` (MPPI) to 500.
* **Nothing moves:** `ros2 topic echo /cmd_vel` should show commands while a goal is active. `ros2 topic hz /scan /odom /clock` should all be non-zero.
* **Depth point cloud appears rotated in RViz:** Gazebo's point-cloud frame convention differs between versions. In `urdf/hospital_robot_sim.urdf.xacro`, change the camera `<gz_frame_id>` from `depth_camera_link` to `depth_camera_optical_frame` and rebuild. Floor points must lie on the floor, or the costmap will fill with phantom obstacles.
* **Robot stops near people and won't continue:** this is the collision monitor's stop zone. It resumes once the path clears. Launch with `use_collision_monitor:=false` to compare behaviour.

## Author

Shabaz Ahmed, M.Tech Industrial Automation and Robotics, Manipal Institute of Technology · shabazahmed1007@gmail.com
