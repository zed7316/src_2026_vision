#!/usr/bin/env python3
import rclpy
import time
import threading
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import Twist
from ai_msgs.msg import PerceptionTargets
from std_msgs.msg import Int32


class Control_Resnet(Node):
    def __init__(self):
        super().__init__('control_resnet')

        self.declare_parameter('v_line', 0.8)
        self.declare_parameter('kp_line', 0.006)
        self.declare_parameter('y_line', 200)
        self.declare_parameter('qrcode_cooldown', 5.0)
        self.declare_parameter('qrcode_switch_delay', 8.0)

        self.v_line = self.get_parameter('v_line').value
        self.kp_line = self.get_parameter('kp_line').value
        self.y_line = self.get_parameter('y_line').value
        self.qrcode_cooldown = self.get_parameter('qrcode_cooldown').value
        self.qrcode_switch_delay = self.get_parameter('qrcode_switch_delay').value

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.lock = threading.Lock()
        self.avoid_ing = 0
        self.current_target_x = 0.0
        self.point_error_last = 0.0

        self.last_qrcode_time = 0.0
        self.qr_scanned_flag = False

        self.current_mode = 'go'

        self.sub_back = self.create_subscription(
            PerceptionTargets,
            '/racing_track_center_detection_back',
            self.target_callback_back,
            qos_profile
        )

        self.sub_go = self.create_subscription(
            PerceptionTargets,
            '/racing_track_center_detection_go',
            self.target_callback_go,
            qos_profile
        )

        self.sub_s = self.create_subscription(
            PerceptionTargets,
            '/racing_track_center_detection_s',
            self.target_callback_s,
            qos_profile
        )

        self.sub_n = self.create_subscription(
            PerceptionTargets,
            '/racing_track_center_detection_n',
            self.target_callback_n,
            qos_profile
        )

        self.sub_qrcode = self.create_subscription(
            Int32,
            '/qrcode_number',
            self.qrcode_callback,
            10
        )

        self.sub_avoid_ing = self.create_subscription(
            Int32,
            '/avoid_ing',
            self.avoid_ing_callback,
            10
        )

        self.sub_obstacle = self.create_subscription(
            PerceptionTargets,
            '/racing_obstacle_detection',
            self.obstacle_callback,
            qos_profile
        )

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel_resnet',
            qos_profile
        )

        self.get_logger().info(f"line follow node started (kp_line={self.kp_line}, v={self.v_line})")
        self.get_logger().info("default mode: 'go'")

    def obstacle_callback(self, msg: PerceptionTargets):
        y_line = 0.0
        max_area_line = 0.0
        best_roi_line = None

        for target in msg.targets:
            if target.type == 'line':
                for roi in target.rois:
                    if roi.confidence <= 0.8:
                        continue
                    y_line = roi.rect.y_offset + roi.rect.height
                    if 119 <= y_line <= 479:
                        area_line = roi.rect.width * roi.rect.height
                        if area_line > max_area_line:
                            max_area_line = area_line
                            best_roi_line = roi

        if best_roi_line is not None:
            y_line = best_roi_line.rect.y_offset + best_roi_line.rect.height
            left_line = best_roi_line.rect.x_offset
            right_line = left_line + best_roi_line.rect.width
            center_x_line = (left_line + right_line) / 2.0

            if self.y_line <= y_line <= 479:
                self.get_logger().info(f"line bottom: {y_line:.1f}, center: {center_x_line:.1f}, switching to 'back'")
                if self.qr_scanned_flag and (time.time() - self.last_qrcode_time >= self.qrcode_switch_delay):
                    self.current_mode = 'back'
                    self.get_logger().info(f"qr scanned {self.qrcode_switch_delay}s ago, switching to 'back'")
                    self.qr_scanned_flag = False

    def qrcode_callback(self, msg: Int32):
        current_time = time.time()

        if current_time - self.last_qrcode_time < self.qrcode_cooldown:
            self.get_logger().info("QR code cooldown active, ignoring")
            return

        self.last_qrcode_time = current_time
        self.qr_scanned_flag = True

        if msg.data == 3:
            self.current_mode = 's'
            self.get_logger().info(f"QR code {msg.data}, switching to 's'")
        elif msg.data == 4:
            self.current_mode = 'n'
            self.get_logger().info(f"QR code {msg.data}, switching to 'n'")

    def avoid_ing_callback(self, msg: Int32):
        with self.lock:
            if msg.data >= self.avoid_ing:
                self.avoid_ing = 5
            elif msg.data == 0 and self.avoid_ing == 0:
                self.avoid_ing = 0

    def target_callback_back(self, msg: PerceptionTargets):
        if self.current_mode == 'back':
            self.process_target(msg)

    def target_callback_go(self, msg: PerceptionTargets):
        if self.current_mode == 'go':
            self.process_target(msg)

    def target_callback_s(self, msg: PerceptionTargets):
        if self.current_mode == 's':
            self.process_target(msg)

    def target_callback_n(self, msg: PerceptionTargets):
        if self.current_mode == 'n':
            self.process_target(msg)

    def process_target(self, msg: PerceptionTargets):
        try:
            if not msg.targets:
                return
            target = msg.targets[0]
            if not target.points:
                return
            points_group = target.points[0]
            if not points_group.point:
                return

            self.current_target_x = float(points_group.point[0].x)
            self.execute_control()

        except Exception as e:
            self.get_logger().warn(f"coordinate parse error: {e}")

    def execute_control(self):
        point_error_now = 320.0 - self.current_target_x

        if abs(point_error_now) <= 3.0:
            point_error = 0.0
            self.point_error_last = 0.0
        else:
            point_error = point_error_now * 0.7 + self.point_error_last * 0.3
            self.point_error_last = point_error

        angular_z = point_error * self.kp_line

        with self.lock:
            if self.avoid_ing > 0:
                angular_z *= 0.5
                self.avoid_ing -= 1

        angular_z = max(-5.0, min(5.0, angular_z))

        twist = Twist()
        twist.linear.x = float(self.v_line)
        twist.angular.z = float(angular_z)
        self.publisher.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = Control_Resnet()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()