#!/bin/bash
# One command: rebuild, (re)start Gazebo + Nav2 + Foxglove bridge, then run a mission.
#   bash /ros2_ws/src/hospital_robot_gazebo/run_hospital_demo.sh                  # ward_a then reception
#   bash /ros2_ws/src/hospital_robot_gazebo/run_hospital_demo.sh pharmacy icu     # your own stops
# Everything keeps running afterwards; press Ctrl-C to stop it all.
source /opt/ros/jazzy/setup.bash
LOG=/ros2_ws/logs; mkdir -p $LOG

echo "== 1/5 Building hospital_robot_gazebo =="
cd /ros2_ws && colcon build --packages-select hospital_robot_gazebo > $LOG/build.log 2>&1 \
  || { echo "!! Build failed:"; tail -30 $LOG/build.log; exit 1; }
source /ros2_ws/install/setup.bash

echo "== 2/5 Stopping any old simulation =="
pkill -INT -f "ros2 launch" 2>/dev/null; sleep 3
pkill -9 -f "gz sim|parameter_bridge|robot_state_publisher|moving_visitor|controller_server|planner_server|bt_navigator|amcl|map_server|behavior_server|velocity_smoother|collision_monitor|smoother_server|waypoint_follower|lifecycle_manager|foxglove_bridge|rviz2|hospital_mission" 2>/dev/null
ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1; sleep 2

cleanup() { echo; echo "== Stopping everything =="; pkill -INT -f "ros2 launch"; sleep 2;
            pkill -9 -f "gz sim|foxglove_bridge" 2>/dev/null; exit 0; }
trap cleanup INT TERM

echo "== 3/5 Starting Gazebo hospital (log: $LOG/sim.log) =="
ros2 launch hospital_robot_gazebo sim.launch.py headless:=true > $LOG/sim.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once >/dev/null 2>&1 && break; sleep 2; done
if ! timeout 5 ros2 topic echo /odom --once >/dev/null 2>&1; then
  echo "!! Robot is not publishing /odom. Errors in sim.log:"; grep -iE "error|exception" $LOG/sim.log | tail -20; exit 1
fi
echo "   Gazebo OK, robot spawned in Reception"

echo "== 4/5 Starting Nav2 + Foxglove bridge (logs: $LOG/nav.log, $LOG/foxglove.log) =="
ros2 launch hospital_robot_gazebo navigation.launch.py rviz:=false > $LOG/nav.log 2>&1 &
ros2 launch foxglove_bridge foxglove_bridge_launch.xml use_sim_time:=true > $LOG/foxglove.log 2>&1 &
for i in $(seq 1 60); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q active && break; sleep 2; done
if ! ros2 lifecycle get /amcl 2>/dev/null | grep -q active; then
  echo "!! Navigation did not start. Errors in nav.log:"; grep -iE "error|fatal" $LOG/nav.log | tail -25; exit 1
fi
echo "   Nav2 OK. Foxglove: ws://127.0.0.1:8765"

STOPS="${*:-ward_a reception}"
echo "== 5/5 Mission: $STOPS =="
ros2 run hospital_robot_gazebo hospital_mission.py $STOPS

echo
echo "== Simulation still running. Send goals from Foxglove (/goal_pose) or another tab: =="
echo "   ros2 run hospital_robot_gazebo hospital_mission.py lobby pharmacy"
echo "   Press Ctrl-C here to stop everything."
wait
