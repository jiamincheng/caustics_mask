#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
import numpy as np


class CausticsMaskNode(Node):
    def __init__(self):
        super().__init__("caustics_mask_node")

        self.declare_parameter("in_image_topic", "/mono_py_driver/img_msg")
        self.declare_parameter("out_mask_topic", "/caustics/mask")

        in_topic = self.get_parameter("in_image_topic").get_parameter_value().string_value
        out_topic = self.get_parameter("out_mask_topic").get_parameter_value().string_value

        self.mask_pub = self.create_publisher(Image, out_topic, 10)
        self.img_sub = self.create_subscription(
            Image,
            in_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(f"Subscribed image topic: {in_topic}")
        self.get_logger().info(f"Publishing mask topic:  {out_topic}")
        self.get_logger().info("Mask rule: upper half 255, lower half 0")

    def image_callback(self, msg: Image):
        h = int(msg.height)
        w = int(msg.width)

        if h <= 0 or w <= 0:
            return

        mask = np.zeros((h, w), dtype=np.uint8)
        mask[: h // 2, :] = 255

        out = Image()
        out.header = msg.header
        out.height = h
        out.width = w
        out.encoding = "mono8"
        out.is_bigendian = 0
        out.step = w
        out.data = mask.tobytes()

        self.mask_pub.publish(out)


def main():
    rclpy.init()
    node = CausticsMaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
