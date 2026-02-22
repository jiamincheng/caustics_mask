#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image


class MaskViewer(Node):
    def __init__(self):
        super().__init__("caustics_mask_viewer")

        self.declare_parameter("mask_topic", "/caustics/mask")
        self.declare_parameter("image_topic", "/mono_py_driver/img_msg")
        self.declare_parameter("show_overlay", True)

        self.mask_topic = str(self.get_parameter("mask_topic").value)
        self.image_topic = str(self.get_parameter("image_topic").value)
        self.show_overlay = bool(self.get_parameter("show_overlay").value)

        self.br = CvBridge()
        self.last_mask = None
        self.last_img_gray = None

        self.sub_mask = self.create_subscription(
            Image, self.mask_topic, self.on_mask, qos_profile_sensor_data
        )

        self.sub_img = self.create_subscription(
            Image, self.image_topic, self.on_img, qos_profile_sensor_data
        )

        self.timer = self.create_timer(0.03, self.on_timer)

        self.get_logger().info(f"sub mask: {self.mask_topic}")
        self.get_logger().info(f"sub image: {self.image_topic}")
        self.get_logger().info(f"show_overlay: {self.show_overlay}")

    def on_mask(self, msg: Image):
        try:
            mask = self.br.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except Exception:
            return
        if mask is None or mask.size == 0:
            return
        self.last_mask = mask.astype(np.uint8)

    def on_img(self, msg: Image):
        try:
            img = self.br.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception:
            return
        if img is None or img.size == 0:
            return

        if len(img.shape) == 2:
            gray = img
        else:
            if img.shape[2] == 3:
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            elif img.shape[2] == 4:
                gray = cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
            else:
                gray = img[:, :, 0]
        self.last_img_gray = gray.astype(np.uint8)

    def on_timer(self):
        if self.last_mask is None:
            return

        cv2.imshow("caustics_mask (white=keep, black=caustics)", self.last_mask)
        cv2.waitKey(1)

        if not self.show_overlay:
            return
        if self.last_img_gray is None:
            return

        img = self.last_img_gray
        mask = self.last_mask

        if mask.shape != img.shape:
            mask = cv2.resize(mask, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)

        vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

        # caustics region is where mask == 0, draw yellow
        caustics = (mask == 0)
        vis[caustics] = (0, 255, 255)

        cv2.imshow("caustics_overlay (yellow=caustics)", vis)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = MaskViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
