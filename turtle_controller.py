#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import math

class TurtleControllerNode(Node):
    def __init__(self):
        super().__init__("turtle_controller")
        self.cmd_vel_publisher_ = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pose_subscriber_ = self.create_subscription(Odometry, "/odom", self.pose_callback, 10)

        self.pointx = 2.0
        self.prointy = 2.0
        self.error = 0.05

        self.get_logger().info("turtle_controller is started.")

    def subangle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    def pose_callback(self, msg: Odometry):

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        sincos = 2 * (q.w * q.z + q.x * q.y)
        coscos = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(sincos, coscos)
        dx = self.pointx - x
        dy = self.prointy - y
        distance = math.sqrt(dx**2 + dy**2)
        angle_to_goal = math.atan2(dy, dx)
        angle_error = self.subangle(angle_to_goal - yaw)

        cmd = Twist()

        if distance > self.error:
            cmd.linear.x = min(0.3, 0.7 * distance) 
            cmd.angular.z = 1.0 * angle_error 
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.get_logger().info("arrived!")

        self.cmd_vel_publisher_.publish(cmd)



def main(args=None):
    rclpy.init(args=args)
    node = TurtleControllerNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
