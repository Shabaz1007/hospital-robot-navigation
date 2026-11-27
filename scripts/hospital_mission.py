#!/usr/bin/env python3
"""Send the hospital robot from one place to another with Nav2.

Examples (with sim.launch.py and navigation.launch.py running):
    ros2 run hospital_robot_gazebo hospital_mission.py pharmacy
    ros2 run hospital_robot_gazebo hospital_mission.py pharmacy icu reception
    ros2 run hospital_robot_gazebo hospital_mission.py --list
    ros2 run hospital_robot_gazebo hospital_mission.py --slam ward_a   # when using slam:=true

Each goal is a NavigateToPose action. Nav2 plans a path on the map, and the
controller + costmaps steer around any obstacle the LiDAR / depth camera sees,
replanning if the corridor is blocked.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry

# Spawn pose in the map (sim.launch.py x, y, yaw). Wheel odometry starts here.
SPAWN_X, SPAWN_Y = -12.5, -6.5

# name: (x, y, yaw) in the map frame (hospital centred on the origin)
LOCATIONS = {
    'reception':      (-12.5, -6.5, 0.0),
    'lobby':          (-9.0, -3.7, 1.57),
    'corridor_west':  (-10.0, 0.0, 0.0),
    'pharmacy':       (-2.0, -7.0, -1.57),
    'laboratory':     (4.5, -3.4, -1.57),
    'store':          (11.2, -3.5, -1.57),
    'corridor':       (0.0, 0.0, 0.0),
    'ward_a':         (-9.5, 5.8, 1.57),
    'ward_b':         (-3.5, 5.0, 1.57),
    'icu':            (3.5, 5.5, 1.57),
    'operating_room': (11.0, 4.3, 1.57),
}


def parse_place(arg):
    """'pharmacy' -> named place; '6.5,10' or '6.5,10,1.57' -> custom x,y[,yaw]."""
    if arg in LOCATIONS:
        return LOCATIONS[arg]
    try:
        vals = [float(v) for v in arg.split(',')]
        if len(vals) in (2, 3):
            return (vals[0], vals[1], vals[2] if len(vals) == 3 else 0.0)
    except ValueError:
        pass
    return None


def pose_from_odom(nav, timeout=10.0):
    """Robot's true map pose = spawn pose + Gazebo wheel odometry (spawn yaw is 0).
    Used to (re)initialise AMCL so it never starts from a wrong pose."""
    msg = []
    sub = nav.create_subscription(Odometry, '/odom', lambda m: msg.append(m), 10)
    end = time.time() + timeout
    while not msg and time.time() < end:
        rclpy.spin_once(nav, timeout_sec=0.2)
    nav.destroy_subscription(sub)
    if not msg:
        return None
    o = msg[-1].pose.pose
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = SPAWN_X + o.position.x
    p.pose.position.y = SPAWN_Y + o.position.y
    p.pose.orientation = o.orientation
    return p


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def main():
    args = [a for a in rclpy.utilities.remove_ros_args(sys.argv)[1:]]
    slam = '--slam' in args          # navigating while mapping (no AMCL)
    args = [a for a in args if a != '--slam']
    if not args or '--list' in args:
        print('Locations:', ', '.join(LOCATIONS))
        print('Usage: ros2 run hospital_robot_gazebo hospital_mission.py <place|x,y[,yaw]> ...')
        return
    unknown = [a for a in args if parse_place(a) is None]
    if unknown:
        print(f'Unknown location(s): {unknown}. Known: {", ".join(LOCATIONS)}')
        return

    rclpy.init()
    nav = BasicNavigator()
    if slam:
        nav.waitUntilNav2Active(localizer='bt_navigator')
    else:
        # Tell AMCL where the robot really is (works even after earlier missions moved it).
        start = pose_from_odom(nav)
        if start is None:
            nav.get_logger().error('No /odom received: is sim.launch.py running?')
            rclpy.shutdown()
            return
        nav.get_logger().info(f'Robot is at ({start.pose.position.x:.1f}, '
                              f'{start.pose.position.y:.1f}); setting AMCL pose')
        nav.setInitialPose(start)
        nav.waitUntilNav2Active(localizer='amcl')
        nav.clearAllCostmaps()

    for place in args:
        x, y, yaw = parse_place(place)
        reached = False
        for attempt in range(1, 4):          # retry a failed goal up to 3 times
            nav.get_logger().info(f'==> Going to {place} ({x:.1f}, {y:.1f})'
                                  + (f' - attempt {attempt}' if attempt > 1 else ''))
            t0 = time.time()
            nav.goToPose(make_pose(nav, x, y, yaw))
            i = 0
            while not nav.isTaskComplete():
                i += 1
                fb = nav.getFeedback()
                if fb and i % 10 == 0:
                    nav.get_logger().info(f'    {place}: {fb.distance_remaining:.1f} m remaining, '
                                          f'recoveries: {fb.number_of_recoveries}')
                time.sleep(0.1)
            result = nav.getResult()
            if result == TaskResult.SUCCEEDED:
                nav.get_logger().info(f'<== Reached {place} in {time.time() - t0:.0f} s')
                reached = True
                break
            if result == TaskResult.CANCELED:
                nav.get_logger().warn(f'Goal to {place} was cancelled')
                break
            nav.get_logger().warn(f'Attempt {attempt} to reach {place} failed; clearing costmaps and retrying')
            nav.clearAllCostmaps()
            time.sleep(2.0)
        if not reached:
            nav.get_logger().error(f'Could not reach {place}; stopping the mission')
            break
        time.sleep(2.0)   # e.g. hand over medicine

    nav.get_logger().info('Mission finished')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
