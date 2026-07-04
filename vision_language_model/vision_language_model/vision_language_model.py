import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from ai_msgs.msg import PerceptionTargets

import cv2
import numpy as np
import threading
import base64
import os
from openai import OpenAI


class PersonLLMNode(Node):
    def __init__(self):
        super().__init__('person_vision_language_node')

        self.declare_parameter('vlm_api_key', '')
        self.declare_parameter('vlm_base_url', '')
        self.declare_parameter('vlm_model', 'default-vision-model')

        api_key = self.get_parameter('vlm_api_key').value
        base_url = self.get_parameter('vlm_base_url').value
        vlm_model = self.get_parameter('vlm_model').value

        if not api_key:
            api_key = os.environ.get('VLM_API_KEY', '')
        if not base_url:
            base_url = os.environ.get('VLM_BASE_URL', '')
        if not vlm_model:
            vlm_model = os.environ.get('VLM_MODEL', 'default-vision-model')

        if not api_key or not base_url:
            self.get_logger().warn("VLM API key or base URL not configured. VLM functionality will be disabled.")
            self.client = None
        else:
            self.client = OpenAI(
                base_url=base_url,
                api_key=api_key,
            )
        self.vlm_model = vlm_model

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

        self.publisher_ = self.create_publisher(
            String,
            '/vision_language_model',
            10
        )

        self.latest_image_data = None
        self.lock = threading.Lock()

        self.is_calling_vlm = False

        self.img_width = 1920
        self.img_height = 1080

    def image_callback(self, msg: CompressedImage):
        with self.lock:
            self.latest_image_data = msg.data

    def target_callback(self, msg: PerceptionTargets):
        if self.is_calling_vlm:
            return

        best_rect = None
        max_area = 0

        for target in msg.targets:
            if target.type == 'person':
                for roi in target.rois:
                    if roi.confidence > 0.8:
                        bottom_y = roi.rect.y_offset + roi.rect.height

                        if (360 - 1) <= bottom_y <= (self.img_height - 1):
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
        color_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        if color_img is None:
            return

        center_x = best_rect.x_offset + best_rect.width / 2.0
        center_y = best_rect.y_offset + best_rect.height / 2.0
        new_width = best_rect.width * 1.2
        new_height = best_rect.height * 1.2

        x_min = max(0, int(center_x - new_width / 2.0))
        y_min = max(0, int(center_y - new_height / 2.0))
        x_max = min(self.img_width, int(center_x + new_width / 2.0))
        y_max = min(self.img_height, int(center_y + new_height / 2.0))

        if x_max <= x_min or y_max <= y_min:
            return

        cropped_roi = color_img[y_min:y_max, x_min:x_max]

        scaled_roi = cv2.resize(cropped_roi, (0, 0), fx=0.8, fy=0.8, interpolation=cv2.INTER_AREA)

        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 50]
        success, compressed_jpg = cv2.imencode('.jpg', scaled_roi, encode_param)

        if not success:
            return

        base64_image = base64.b64encode(compressed_jpg.tobytes()).decode("utf-8")

        self.is_calling_vlm = True
        threading.Thread(target=self.call_vlm, args=(base64_image,), daemon=True).start()

    def call_vlm(self, base64_image):
        if not self.client:
            self.get_logger().warn("VLM client not initialized. Skipping VLM call.")
            self.is_calling_vlm = False
            return

        try:
            response_msg = String()
            response_msg.data = "start"
            self.publisher_.publish(response_msg)
            self.get_logger().info("Image sent to VLM, waiting for response...")

            completion = self.client.chat.completions.create(
                model=self.vlm_model,
                messages=[
                    {
                        "role": "user",
                        "content": [
                            {"type": "text", "text": "Describe the person in the image"},
                            {
                                "type": "image_url",
                                "image_url": {
                                    "url": f"data:image/jpeg;base64,{base64_image}",
                                }
                            },
                        ],
                    }
                ],
                max_tokens=300,
            )

            result_text = completion.choices[0].message.content
            response_msg.data = result_text
            self.publisher_.publish(response_msg)
            self.get_logger().info(f"VLM response: {result_text}")

        except Exception as e:
            self.get_logger().error(f"VLM call error: {str(e)}")
            response_msg = String()
            response_msg.data = "error"
            self.publisher_.publish(response_msg)

        finally:
            self.is_calling_vlm = False


def main(args=None):
    rclpy.init(args=args)
    node = PersonLLMNode()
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