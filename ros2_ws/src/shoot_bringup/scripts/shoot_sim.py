#!/usr/bin/env python3
"""Record simulated fire requests without sending serial commands or claiming hits."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt32


class ShootRequestLogger(Node):
    def __init__(self):
        super().__init__("shoot_sim")
        self.request_count = 0
        self.count_pub = self.create_publisher(UInt32, "/shoot_sim/request_count", 10)
        self.request_sub = self.create_subscription(String, "/shoot", self.on_request, 10)
        self.get_logger().info(
            "SIMULATION ONLY: listening on /shoot; no serial device is opened and no hit is reported"
        )

    def on_request(self, msg):
        self.request_count += 1
        count = UInt32()
        count.data = self.request_count
        self.count_pub.publish(count)
        self.get_logger().info(
            "SIMULATION ONLY: recorded fire request {} (payload={!r}); no actuator feedback".format(
                self.request_count, msg.data
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = ShootRequestLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
