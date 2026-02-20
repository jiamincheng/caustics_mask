import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import numpy as np


class CausticsMaskNode(Node):
    def __init__(self):
        super().__init__("caustics_mask_node")

        self.declare_parameter("in_image_topic", "/mono_py_driver/img_msg")
        self.declare_parameter("out_mask_topic", "/caustics/mask")

        in_topic = self.get_parameter("in_image_topic").get_parameter_value().string_value
        out_topic = self.get_parameter("out_mask_topic").get_parameter_value().string_value

        self.bridge = CvBridge()

        self.pub_mask = self.create_publisher(Image, out_topic, 10)
        self.sub_img = self.create_subscription(Image, in_topic, self.img_callback, 10)

        self.frame_count = 0

        self.get_logger().info("mask_creator started")
        self.get_logger().info(f"Subscribe image topic: {in_topic}")
        self.get_logger().info(f"Publish mask topic: {out_topic}")
        self.get_logger().info("Mask definition: 0 means reliable, 255 means caustics unreliable")
        self.get_logger().info("Current version: fake mask top half=255, bottom half=0")

    def img_callback(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as e:
            self.get_logger().error(f"cv_bridge convert failed: {e}")
            return

        h, w = cv_img.shape[:2]

        mask = np.zeros((h, w), dtype=np.uint8)

        # Fake caustics mask for verification:
        # top half = caustics (unreliable) -> 255
        # bottom half = reliable -> 0
        mask[: h // 2, :] = 255

        mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding="mono8")
        mask_msg.header = msg.header
        self.pub_mask.publish(mask_msg)

        self.frame_count += 1

        if self.frame_count % 30 == 0:
            sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
            caustics_ratio = float(np.count_nonzero(mask)) / float(h * w)
            self.get_logger().info(
                f"mask_creator alive | frame={self.frame_count} | size={w}x{h} | stamp={sec:.6f} | caustics_ratio={caustics_ratio:.3f}"
            )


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

