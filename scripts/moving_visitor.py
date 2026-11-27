#!/usr/bin/env python3
"""Walk a 'visitor' model back and forth in Gazebo (a dynamic obstacle).

The visitor model carries the Gazebo VelocityControl + OdometryPublisher systems.
This node sends /model/<name>/cmd_vel and reverses direction after travelling
`distance` metres along `axis`, measured from where the visitor started.

Visitors are polite: a visitor stops while the robot is within `yield_radius`
metres. (VelocityControl ignores contacts, so a visitor that kept walking would
shove the 44 kg robot over.)
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node


class MovingVisitor(Node):
    def __init__(self):
        super().__init__('moving_visitor')
        self.name = self.declare_parameter('model_name', 'visitor_1').value
        # 'x' or 'along_y' (a bare 'y' would be read by YAML as the boolean True)
        self.axis = 'x' if str(self.declare_parameter('axis', 'x').value) == 'x' else 'y'
        self.distance = float(self.declare_parameter('distance', 3.0).value)
        self.speed = float(self.declare_parameter('speed', 0.4).value)
        self.pause = float(self.declare_parameter('pause_at_ends', 2.0).value)
        # where the visitor and the robot start in the world (for the yield check)
        self.start_xy = (float(self.declare_parameter('start_x', 0.0).value),
                         float(self.declare_parameter('start_y', 0.0).value))
        self.robot_spawn = (float(self.declare_parameter('robot_spawn_x', 0.0).value),
                            float(self.declare_parameter('robot_spawn_y', 0.0).value))
        self.yield_radius = float(self.declare_parameter('yield_radius', 1.5).value)

        self.pub = self.create_publisher(Twist, f'/model/{self.name}/cmd_vel', 10)
        self.create_subscription(Odometry, f'/model/{self.name}/odometry', self.on_odom, 10)
        # the robot's TRUE pose from Gazebo (wheel odometry drifts during long runs)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_robot_odom, 10)
        self.robot_first = None
        self.first = None      # first visitor odometry position
        self.yaw = 0.0
        self.offset = (0.0, 0.0)
        self.pos = None
        self.robot_xy = None
        self.direction = 1.0
        self.pause_until = None
        self.yielding = False
        self.create_timer(0.1, self.step)
        self.get_logger().info(f'{self.name}: walking {self.distance} m along {self.axis} '
                               f'at {self.speed} m/s, yields within {self.yield_radius} m')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.first is None:
            self.first = (p.x, p.y)
        self.offset = (p.x - self.first[0], p.y - self.first[1])
        self.pos = self.offset[0] if self.axis == 'x' else self.offset[1]
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_robot_odom(self, msg):
        p = msg.pose.pose.position
        if self.robot_first is None:
            self.robot_first = (p.x, p.y)
        self.robot_xy = (self.robot_spawn[0] + p.x - self.robot_first[0],
                         self.robot_spawn[1] + p.y - self.robot_first[1])

    def robot_close(self):
        if self.robot_xy is None:
            return False
        vx = self.start_xy[0] + self.offset[0]
        vy = self.start_xy[1] + self.offset[1]
        d = math.hypot(vx - self.robot_xy[0], vy - self.robot_xy[1])
        # hysteresis: stop inside yield_radius, only walk on once the robot is 1.5 m further away
        return d < (self.yield_radius + 1.5 if self.yielding else self.yield_radius)

    def step(self):
        cmd = Twist()
        if self.pos is None:          # no odometry yet: stand still
            self.pub.publish(cmd)
            return
        close = self.robot_close()
        if close != self.yielding:
            self.yielding = close
            self.get_logger().info(f'{self.name}: ' + ('robot nearby, waiting' if close
                                                       else 'path clear, walking'))
        if close:
            # A visitor crossing the corridor (axis y) steps aside to the end of its line
            # that is farther from the robot, so it never waits in the middle of the corridor.
            if self.axis == 'y' and self.robot_xy is not None:
                target = 0.0 if abs(self.start_xy[1] - self.robot_xy[1]) > \
                    abs(self.start_xy[1] + self.distance - self.robot_xy[1]) else self.distance
                err = target - self.pos
                if abs(err) > 0.05:
                    self.drive(0.0, max(-self.speed, min(self.speed, 1.5 * err)))
                    return
            self.drive(0.0, 0.0)
            return
        now = self.get_clock().now()
        if self.pause_until is not None:
            if now < self.pause_until:
                self.pub.publish(cmd)
                return
            self.pause_until = None
        if self.direction > 0 and self.pos >= self.distance:
            self.direction = -1.0
            self.pause_until = now + Duration(seconds=self.pause)
        elif self.direction < 0 and self.pos <= 0.0:
            self.direction = 1.0
            self.pause_until = now + Duration(seconds=self.pause)
        v = self.direction * self.speed if self.pause_until is None else 0.0
        if self.axis == 'x':
            self.drive(v, 0.0)
        else:
            self.drive(0.0, v)
        return

    def drive(self, along_x, along_y):
        """Move in the world frame, pulled back onto the walking line, heading held at 0."""
        cmd = Twist()
        if self.axis == 'x':
            along_y += -0.5 * self.offset[1]
        else:
            along_x += -0.5 * self.offset[0]
        # VelocityControl takes body-frame velocities: rotate by -yaw, and turn back to yaw 0
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
        cmd.linear.x = c * along_x + s_ * along_y
        cmd.linear.y = -s_ * along_x + c * along_y
        cmd.angular.z = -1.0 * self.yaw
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = MovingVisitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
