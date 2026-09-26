"""Runs on the Pi: echoes every /rtt/ping message straight back on /rtt/pong.

Kept as dumb as possible so the measured time is the network + DDS, not this node.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header


class RttEcho(Node):
    def __init__(self):
        super().__init__("rtt_echo")
        self.pub = self.create_publisher(Header, "/rtt/pong", 10)
        self.create_subscription(Header, "/rtt/ping", self.pub.publish, 10)
        self.get_logger().info("echoing /rtt/ping -> /rtt/pong")


def main():
    rclpy.init()
    rclpy.spin(RttEcho())


if __name__ == "__main__":
    main()
