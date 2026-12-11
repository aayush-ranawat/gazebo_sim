#!/usr/bin/env python3
"""Convert ackermann_msgs/AckermannDriveStamped (F1TENTH-style `drive` topic)
into geometry_msgs/Twist for the Gazebo AckermannSteering system.

    omega = v * tan(steering_angle) / wheelbase

Note: the steering angle only takes effect while speed != 0 (Twist has no
separate steering field).
"""
import math

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist


class AckermannToTwist(Node):
    def __init__(self):
        super().__init__('ackermann_to_twist')
        self.wheelbase = self.declare_parameter('wheelbase', 0.33).value
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(AckermannDriveStamped, 'drive', self.on_drive, 10)

    def on_drive(self, msg: AckermannDriveStamped):
        v = msg.drive.speed
        delta = msg.drive.steering_angle
        twist = Twist()
        twist.linear.x = v
        twist.angular.z = v * math.tan(delta) / self.wheelbase
        self.pub.publish(twist)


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
