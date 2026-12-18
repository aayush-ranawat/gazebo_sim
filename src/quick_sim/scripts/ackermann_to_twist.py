#!/usr/bin/env python3
"""Convert ackermann_msgs/AckermannDriveStamped (the `ackermann_cmd` topic both real cars use)
into geometry_msgs/Twist on `cmd_vel` for the Gazebo AckermannSteering system.

    omega = v * tan(steering_angle) / wheelbase

- The steering angle only takes effect while speed != 0 (Twist has no separate steering field).
- Like the real drivers (acker_driver cmd_timeout_s, qcar_ackermann.py COMMAND_TIMEOUT), the car
  stops when no ackermann_cmd has arrived for `timeout` seconds: Gazebo itself would keep
  applying the last cmd_vel forever. The stop is sent once, so nodes that publish cmd_vel
  directly are not overridden.
"""
import math

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist


class AckermannToTwist(Node):
    def __init__(self):
        super().__init__('ackermann_to_twist')
        self.wheelbase = self.declare_parameter('wheelbase', 0.25725).value
        self.timeout = self.declare_parameter('timeout', 0.5).value
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(AckermannDriveStamped, 'ackermann_cmd', self.on_drive, 10)
        self.last_cmd = None   # time of the last ackermann_cmd while driving; None = stopped
        self.create_timer(0.05, self.check_timeout)

    def on_drive(self, msg: AckermannDriveStamped):
        v = msg.drive.speed
        delta = msg.drive.steering_angle
        twist = Twist()
        twist.linear.x = v
        twist.angular.z = v * math.tan(delta) / self.wheelbase
        self.pub.publish(twist)
        self.last_cmd = self.get_clock().now()

    def check_timeout(self):
        if self.last_cmd is None:
            return
        if (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9 > self.timeout:
            self.pub.publish(Twist())
            self.last_cmd = None


def main():
    rclpy.init()
    node = AckermannToTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
