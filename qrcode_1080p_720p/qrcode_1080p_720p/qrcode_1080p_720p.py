#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32
from ai_msgs.msg import PerceptionTargets

import cv2
import numpy as np
import threading
from pyzbar.pyzbar import decode, ZBarSymbol


class QRcode_1080p_720p(Node):
    def __init__(self):
        super().__init__('qrcode_1080p_720p_node')

        self.declare_parameter('img_width', 640)
        self.declare_parameter('img_height', 480)
        self.declare_parameter('min_confidence', 0.8)
        self.declare_parameter('min_bottom_y', 119)
        self.declare_parameter('roi_expand_ratio', 1.2)

        self.img_width = self.get_parameter('img_width').value
        self.img_height = self.get_parameter('img_height').value
        self.min_confidence = self.get_parameter('min_confidence').value
        self.min_bottom_y = self.get_parameter('min_bottom_y').value
        self.roi_expand_ratio = self.get_parameter('roi_expand_ratio').value

        qos_best_effort = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.img_sub = self.create_subscription(
            CompressedImage,
            '/jpeg_img',
            self.image_callback,
            qos_best_effort
        )

        self.target_sub = self.create_subscription(
            PerceptionTargets,
            '/racing_obstacle_detection',
            self.target_callback,
            qos_best_effort
        )

        self.result_pub = self.create_publisher(Int32, '/qrcode_number', 10)

        self.latest_image_data = None
        self.lock = threading.Lock()

    def image_callback(self, msg: CompressedImage):
        with self.lock:
            self.latest_image_data = msg.data

    def target_callback(self, msg: PerceptionTargets):
        best_rect = None
        max_area = 0

        for target in msg.targets:
            if target.type == 'qrcode':
                for roi in target.rois:
                    if roi.confidence > self.min_confidence:
                        bottom_y = roi.rect.y_offset + roi.rect.height
                        if self.min_bottom_y <= bottom_y <= (self.img_height - 1):
                            area = roi.rect.width * roi.rect.height
                            if area > max_area:
                                max_area = area
                                best_rect = roi.rect

        if best_rect is None:
            return

        img_bytes = None
        with self.lock:
            if self.latest_image_data is None:
                return
            img_bytes = self.latest_image_data

        np_arr = np.frombuffer(img_bytes, np.uint8)
        gray_img = cv2.imdecode(np_arr, cv2.IMREAD_GRAYSCALE)

        if gray_img is None:
            return

        center_x = best_rect.x_offset + best_rect.width / 2.0
        center_y = best_rect.y_offset + best_rect.height / 2.0
        new_width = best_rect.width * self.roi_expand_ratio
        new_height = best_rect.height * self.roi_expand_ratio

        x_min = max(0, int(center_x - new_width / 2.0))
        y_min = max(0, int(center_y - new_height / 2.0))
        x_max = min(self.img_width, int(center_x + new_width / 2.0))
        y_max = min(self.img_height, int(center_y + new_height / 2.0))

        if x_max <= x_min or y_max <= y_min:
            return

        cropped_roi = gray_img[y_min:y_max, x_min:x_max]

        barcodes = decode(cropped_roi, symbols=[ZBarSymbol.QRCODE])

        for barcode in barcodes:
            barcode_data = barcode.data.decode("utf-8")
            self.get_logger().info(f"QR result: {barcode_data}")

            publish_val = None

            if barcode_data == "ClockWise":
                publish_val = 3
            elif barcode_data == "AntiClockWise":
                publish_val = 4
            else:
                try:
                    num = int(barcode_data)
                    if 1 <= num <= 9999:
                        publish_val = 3 if num % 2 != 0 else 4
                except ValueError:
                    pass

            if publish_val is not None:
                msg_out = Int32()
                msg_out.data = publish_val
                self.result_pub.publish(msg_out)
                break


def main(args=None):
    rclpy.init(args=args)
    node = QRcode_1080p_720p()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()