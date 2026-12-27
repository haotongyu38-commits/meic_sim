#!/usr/bin/env python3
"""Manual BR state publisher for dataset collection without a connected MCU."""
from meic_livo_msgs.msg import RobotState
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header


class DatasetState(Node):
    def __init__(self):
        super().__init__("dataset_state")
        self.declare_parameter("holding", False)
        self.declare_parameter("remaining_s", -1)
        self.publisher = self.create_publisher(RobotState, "/meic/robot_state", 10)
        self.create_timer(0.1, self.publish)

    def publish(self):
        self.publisher.publish(RobotState(
            header=Header(stamp=self.get_clock().now().to_msg()),
            holding=self.get_parameter("holding").value,
            remaining_s=self.get_parameter("remaining_s").value,
        ))


def main():
    rclpy.init()
    node = DatasetState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
