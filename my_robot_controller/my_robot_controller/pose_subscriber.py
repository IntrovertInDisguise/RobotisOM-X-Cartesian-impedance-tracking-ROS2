#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose # We need this message type to read coordinates

class PoseSubscriberNode(Node):
    def __init__(self):
        super().__init__("pose_subscriber")
        
        # Create a listener on the "/turtle1/pose" topic
        self.pose_subscriber_ = self.create_subscription(
            Pose, 
            "/turtle1/pose", 
            self.pose_callback, 
            10
        )
        self.get_logger().info("Pose Subscriber Node Started!")

    # This function runs EVERY time the turtle moves
    def pose_callback(self, msg: Pose):
        self.get_logger().info(f"Turtle is at X: {str(msg.x)}, Y: {str(msg.y)}")

def main(args=None):
    rclpy.init(args=args)
    node = PoseSubscriberNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()