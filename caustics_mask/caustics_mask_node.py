#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image


def percentile_threshold(arr: np.ndarray, pct: float) -> float:
    return float(np.percentile(arr.reshape(-1), pct))


def remove_small_components(mask_u8: np.ndarray, min_area: int = 50) -> np.ndarray:
    if min_area <= 0:
        return mask_u8
    num, labels, stats, _ = cv2.connectedComponentsWithStats(mask_u8, connectivity=8)
    out = np.zeros_like(mask_u8)
    for i in range(1, num):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area >= min_area:
            out[labels == i] = 255
    return out


def detect_caustics_union_bright_and_highfreq(
    bgr: np.ndarray,
    bright_pct: float = 95.0,
    blur_sigma: float = 25.0,
    energy_pct: float = 85.0,
    hf_bright_pct: float = 40.0,
    morph_ksize: int = 3,
    close_iter: int = 1,
    do_open: bool = False,
    dilate_iter: int = 1,
    min_area: int = 50
) -> np.ndarray:
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    t_gray = percentile_threshold(gray, bright_pct)
    bright_candidate = (gray > t_gray)

    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    L = lab[:, :, 0] / 255.0

    low = cv2.GaussianBlur(L, (0, 0), blur_sigma)
    high = L - low
    energy = np.abs(high)

    t_energy = percentile_threshold(energy, energy_pct)
    t_hf_bright = percentile_threshold(L, hf_bright_pct)
    highfreq_candidate = (energy > t_energy) & (L > t_hf_bright)

    mask_raw = bright_candidate | highfreq_candidate
    mask_raw_u8 = (mask_raw.astype(np.uint8) * 255)

    k = morph_ksize if (morph_ksize % 2 == 1) else (morph_ksize + 1)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))

    mask_u8 = mask_raw_u8.copy()

    if close_iter > 0:
        mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_CLOSE, kernel, iterations=int(close_iter))

    if do_open:
        mask_u8 = cv2.morphologyEx(mask_u8, cv2.MORPH_OPEN, kernel, iterations=1)

    if dilate_iter > 0:
        mask_u8 = cv2.dilate(mask_u8, kernel, iterations=int(dilate_iter))

    mask_u8 = remove_small_components(mask_u8, min_area=int(min_area))
    return mask_u8


class CausticsMaskNode(Node):
    def __init__(self):
        super().__init__("caustics_mask_node")

        self.declare_parameter("image_topic", "/mono_py_driver/img_msg")
        self.declare_parameter("mask_topic", "/caustics/mask")

        self.declare_parameter("bright_pct", 95.0)
        self.declare_parameter("blur_sigma", 25.0)
        self.declare_parameter("energy_pct", 85.0)
        self.declare_parameter("hf_bright_pct", 40.0)

        self.declare_parameter("morph_ksize", 3)
        self.declare_parameter("close_iter", 1)
        self.declare_parameter("do_open", False)
        self.declare_parameter("dilate_iter", 1)
        self.declare_parameter("min_area", 50)

        self.declare_parameter("mask_extra_dilate", 2)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.mask_topic = str(self.get_parameter("mask_topic").value)

        self.br = CvBridge()

        self.pub_mask = self.create_publisher(Image, self.mask_topic, qos_profile_sensor_data)
        self.sub_img = self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)

        self.get_logger().info(f"Subscribed image topic: {self.image_topic}")
        self.get_logger().info(f"Publishing mask topic: {self.mask_topic}")

    def on_image(self, msg: Image):
        try:
            cv_img = self.br.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge failed: {e}")
            return

        if cv_img is None or cv_img.size == 0:
            return

        if len(cv_img.shape) == 2:
            bgr = cv2.cvtColor(cv_img.astype(np.uint8), cv2.COLOR_GRAY2BGR)
        else:
            if cv_img.shape[2] == 3:
                bgr = cv_img.astype(np.uint8)
            elif cv_img.shape[2] == 4:
                bgr = cv2.cvtColor(cv_img.astype(np.uint8), cv2.COLOR_BGRA2BGR)
            else:
                bgr = cv_img[:, :, :3].astype(np.uint8)

        bright_pct = float(self.get_parameter("bright_pct").value)
        blur_sigma = float(self.get_parameter("blur_sigma").value)
        energy_pct = float(self.get_parameter("energy_pct").value)
        hf_bright_pct = float(self.get_parameter("hf_bright_pct").value)

        morph_ksize = int(self.get_parameter("morph_ksize").value)
        close_iter = int(self.get_parameter("close_iter").value)
        do_open = bool(self.get_parameter("do_open").value)
        dilate_iter = int(self.get_parameter("dilate_iter").value)
        min_area = int(self.get_parameter("min_area").value)

        mask_extra_dilate = int(self.get_parameter("mask_extra_dilate").value)

        caustics_u8 = detect_caustics_union_bright_and_highfreq(
            bgr=bgr,
            bright_pct=bright_pct,
            blur_sigma=blur_sigma,
            energy_pct=energy_pct,
            hf_bright_pct=hf_bright_pct,
            morph_ksize=morph_ksize,
            close_iter=close_iter,
            do_open=do_open,
            dilate_iter=dilate_iter,
            min_area=min_area
        )

        if mask_extra_dilate > 0:
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
            caustics_u8 = cv2.dilate(caustics_u8, kernel, iterations=mask_extra_dilate)

        clean_mask = np.zeros_like(caustics_u8, dtype=np.uint8)
        clean_mask[caustics_u8 == 0] = 255

        out = self.br.cv2_to_imgmsg(clean_mask, encoding="mono8")
        out.header = msg.header
        self.pub_mask.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CausticsMaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
