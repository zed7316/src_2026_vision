#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import Twist
from ai_msgs.msg import PerceptionTargets
from std_msgs.msg import Int32


class Control_yolo(Node):
    def __init__(self):
        super().__init__('control_yolo')

        self.declare_parameter('y_p', 435)
        self.declare_parameter('y_qrcode', 167)
        self.declare_parameter('y_zt', 155)
        self.declare_parameter('v_avoid', 0.8)
        self.declare_parameter('kp_avoid', 0.0035)

        self.y_p = self.get_parameter('y_p').value
        self.y_qrcode = self.get_parameter('y_qrcode').value
        self.y_zt = self.get_parameter('y_zt').value
        self.v_avoid = self.get_parameter('v_avoid').value
        self.kp_avoid = self.get_parameter('kp_avoid').value

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.subscription = self.create_subscription(
            PerceptionTargets,
            '/racing_obstacle_detection',
            self.obstacle_callback,
            qos_profile
        )

        self.pub_p = self.create_publisher(Int32, '/p', 10)
        self.pub_avoid_ing = self.create_publisher(Int32, '/avoid_ing', 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_yolo', qos_profile)

        self.avoid_ing = 0
        self.avoid_counter = 0
        self.avoid_direction = 0
        self.avoid_error_last = 0.0

        self.get_logger().info("control_yolo node started")

    def _find_best_roi(self, msg, target_type, min_confidence=0.6):
        best_roi = None
        max_area = 0.0
        for target in msg.targets:
            if target.type == target_type:
                for roi in target.rois:
                    if roi.confidence <= min_confidence:
                        continue
                    bottom_y = roi.rect.y_offset + roi.rect.height
                    if 119 <= bottom_y <= 479:
                        area = roi.rect.width * roi.rect.height
                        if area > max_area:
                            max_area = area
                            best_roi = roi
        return best_roi

    def obstacle_callback(self, msg: PerceptionTargets):
        try:
            best_roi_p = self._find_best_roi(msg, 'p')
            center_x_p = 0.0
            y_p = 0.0

            if best_roi_p is not None:
                y_p = best_roi_p.rect.y_offset + best_roi_p.rect.height
                left_p = best_roi_p.rect.x_offset
                right_p = left_p + best_roi_p.rect.width
                center_x_p = (left_p + right_p) / 2.0

                msg_out = Int32()
                msg_out.data = 2
                self.pub_p.publish(msg_out)

                if self.y_p <= y_p <= 479:
                    msg_out.data = 1
                    self.pub_p.publish(msg_out)
                    self.get_logger().info(f"stop sign bottom: {y_p:.1f}")

            best_roi_qrcode = self._find_best_roi(msg, 'qrcode')
            center_x_qrcode = 0.0
            y_qrcode = 0.0

            if best_roi_qrcode is not None:
                y_qrcode = best_roi_qrcode.rect.y_offset + best_roi_qrcode.rect.height
                left_qrcode = best_roi_qrcode.rect.x_offset
                right_qrcode = left_qrcode + best_roi_qrcode.rect.width
                center_x_qrcode = (left_qrcode + right_qrcode) / 2.0

                if self.y_qrcode <= y_qrcode <= 479:
                    self.get_logger().info(f"QR code bottom: {y_qrcode:.1f}")

            best_roi_zt = self._find_best_roi(msg, 'zt')

            if best_roi_zt is not None:
                y_zt = best_roi_zt.rect.y_offset + best_roi_zt.rect.height
                left_zt = best_roi_zt.rect.x_offset
                right_zt = left_zt + best_roi_zt.rect.width
                center_x_zt = (left_zt + right_zt) / 2.0

                self.get_logger().info(f"cone bottom: {y_zt:.1f}, center X: {center_x_zt:.1f}")

                if self.y_zt <= y_zt <= 479:
                    car_direction = 0

                    if self.avoid_counter > 0:
                        car_direction = self.avoid_direction
                        self.avoid_counter -= 1
                    else:
                        if center_x_p != 0:
                            car_direction = -1 if center_x_p <= center_x_zt else 1
                        elif self.y_qrcode <= y_qrcode <= 479:
                            car_direction = -1 if center_x_qrcode <= center_x_zt else 1
                        else:
                            car_direction = -1 if center_x_zt >= 320 else 1
                        self.avoid_direction = car_direction
                        self.avoid_counter = 3

                    avoid_error_now = 0.0
                    if car_direction == -1:
                        avoid_error_now = 639.0 - center_x_zt
                    elif car_direction == 1:
                        avoid_error_now = 0.0 - center_x_zt

                    if abs(avoid_error_now) <= 3.0:
                        avoid_error = 0.0
                        self.avoid_error_last = 0.0
                    else:
                        avoid_error = avoid_error_now * 0.7 + self.avoid_error_last * 0.3
                        self.avoid_error_last = avoid_error

                    angular_z = avoid_error * self.kp_avoid
                    angular_z = max(-5.0, min(5.0, angular_z))

                    twist = Twist()
                    twist.linear.x = float(self.v_avoid)
                    twist.angular.z = float(angular_z)
                    self.publisher.publish(twist)
                    self.avoid_ing = 5
                else:
                    self._reset_avoid_state()
            else:
                self._reset_avoid_state()

            msg_avoid = Int32()
            msg_avoid.data = self.avoid_ing
            self.pub_avoid_ing.publish(msg_avoid)

        except Exception as e:
            self.get_logger().error(f"data processing error: {e}")

    def _reset_avoid_state(self):
        self.avoid_ing = 0
        self.avoid_counter = 0
        self.avoid_direction = 0
        self.avoid_error_last = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = Control_yolo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()