#!/bin/bash
# Desktop version of the demo for the Ubuntu VM: Gazebo window + RViz + mission.
#   hospital_demo                      # Reception -> Ward A -> Reception
#   hospital_demo pharmacy icu         # your own stops
# Options (environment variables):  GAZEBO_GUI=0  hides the Gazebo window (faster)
#                                   RVIZ=0        no RViz
#                                   SENSOR_ENGINE=ogre   engine for the LiDAR/camera (default ogre2)
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
LOG=~/ros2_ws/logs; mkdir -p $LOG
HEADLESS=$([ "${GAZEBO_GUI:-1}" = "0" ] && echo true || echo false)
RVIZ_ON=$([ "${RVIZ:-1}" = "0" ] && echo false || echo true)
# In this VM: the simulation server (LiDAR + camera) renders with Mesa in software,
# exactly like the Docker setup that works; only the Gazebo window uses the VM's 3D GPU.
#  - ogre (v1) LiDAR gave wrong ranges, ogre2 on the VM GPU gave no hits at all.
SENSOR_ENGINE=${SENSOR_ENGINE:-ogre2}
GUI_ENGINE=${GUI_ENGINE:-ogre}
PKG=~/ros2_ws/install/hospital_robot_gazebo/share/hospital_robot_gazebo
# VM: LiDAR-only navigation (the depth point cloud makes phantom obstacles here)
WORLD=$PKG/worlds/hospital_lidar.sdf
PARAMS=$PKG/config/nav2_params_lidar.yaml

echo "== Stopping any old run =="
pkill -INT -f "ros2 launch" 2>/dev/null; sleep 3
pkill -9 -f "gz sim|parameter_bridge|robot_state_publisher|moving_visitor|controller_server|planner_server|bt_navigator|amcl|map_server|behavior_server|velocity_smoother|collision_monitor|smoother_server|waypoint_follower|lifecycle_manager|rviz2|hospital_mission" 2>/dev/null
copy_logs() { [ -d /mnt/hgfs/ros2_ws ] && mkdir -p /mnt/hgfs/ros2_ws/logs_vm && cp $LOG/*.log /mnt/hgfs/ros2_ws/logs_vm/ 2>/dev/null; }
cleanup() { echo; echo "== Stopping everything =="; copy_logs; pkill -INT -f "ros2 launch"; sleep 2; pkill -9 -f "gz sim" 2>/dev/null; exit 0; }
trap cleanup INT TERM

echo "== Starting Gazebo hospital (window: $([ $HEADLESS = true ] && echo off || echo on)) =="
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch hospital_robot_gazebo sim.launch.py headless:=true \
  render_engine_server:=$SENSOR_ENGINE world:=$WORLD > $LOG/sim.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once >/dev/null 2>&1 && break; sleep 2; done
timeout 5 ros2 topic echo /odom --once >/dev/null 2>&1 || { echo "!! Robot not running:"; grep -iE "error|exception" $LOG/sim.log | tail -20; exit 1; }
echo "   Gazebo OK"
if [ "$HEADLESS" = false ]; then   # separate Gazebo window, drawn with the VM's 3D GPU
  GZ_SIM_RESOURCE_PATH=~/ros2_ws/install/hospital_robot_description/share:$GZ_SIM_RESOURCE_PATH \
    gz sim -g --render-engine-gui $GUI_ENGINE > $LOG/gui.log 2>&1 &
fi
# LiDAR health check: real distances to walls (should vary, e.g. min ~1 m, max ~8 m at Reception)
python3 - <<'PY' 2>/dev/null | tee $LOG/lidar_check.log
import math, rclpy, time
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('lidar_check'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), 10)
t = time.time()
while not got and time.time() - t < 15: rclpy.spin_once(n, timeout_sec=0.5)
if not got: print('   LiDAR: NO /scan received')
else:
    m = got[-1]; r = [x for x in m.ranges if math.isfinite(x)]; s = sorted(r)
    print(f'   LiDAR: {len(r)}/{len(m.ranges)} hits, min {s[0]:.2f} m, median {s[len(s)//2]:.2f} m, '
          f'max {s[-1]:.2f} m, front {m.ranges[len(m.ranges)//2]:.2f} m' if r else '   LiDAR: no hits')
PY

echo "== Starting Nav2 (RViz: $RVIZ_ON) =="
ros2 launch hospital_robot_gazebo navigation.launch.py rviz:=$RVIZ_ON params_file:=$PARAMS > $LOG/nav.log 2>&1 &
for i in $(seq 1 60); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q active && break; sleep 2; done
ros2 lifecycle get /amcl 2>/dev/null | grep -q active || { echo "!! Nav2 did not start:"; grep -iE "error|fatal" $LOG/nav.log | tail -25; exit 1; }
echo "   Nav2 OK"

STOPS="${*:-ward_a reception}"
echo "== Mission: $STOPS =="
ros2 run hospital_robot_gazebo hospital_mission.py $STOPS
copy_logs
echo
echo "== Still running: click 'Nav2 Goal' in RViz to send more goals. Ctrl-C to stop. =="
wait
