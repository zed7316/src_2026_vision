#!/usr/bin/env python3
import rclpy
import time
import signal
from threading import Lock
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import Twist
from std_msgs.msg import Int32


class Control_Master(Node):
    def __init__(self):
        super().__init__('control_master')

        self.declare_parameter('qrcode_cooldown', 5.0)
        self.declare_parameter('timeout', 0.05)
        self.declare_parameter('timer_period', 0.03)

        self.qrcode_cooldown = self.get_parameter('qrcode_cooldown').value
        self.timeout = self.get_parameter('timeout').value
        timer_period = self.get_parameter('timer_period').value

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.flag_p = False
        self.flag_qrcode = False

        self.twist_lock = Lock()
        self.twist_yolo = Twist()
        self.twist_resnet = Twist()

        self.last_qrcode_time = 0.0
        self.qrcode_action_counter = 0

        self.last_yolo_time = 0.0
        self.last_resnet_time = 0.0

        self.avoid_number = 0
        self.current_dir = 0
        self.recovery_angular_z = 0.0

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            qos_profile
        )

        self.cmd_vel_resnet = self.create_subscription(
            Twist, '/cmd_vel_resnet', self.cmd_vel_resnet_callback, qos_profile)

        self.cmd_vel_yolo = self.create_subscription(
            Twist, '/cmd_vel_yolo', self.cmd_vel_yolo_callback, qos_profile)

        self.qrcode_sub = self.create_subscription(
            Int32, '/qrcode_number', self.qrcode_callback, 10)

        self.p_sub = self.create_subscription(
            Int32, '/p', self.p_callback, 10)

        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info("control_master node started")

    def p_callback(self, msg: Int32):
        if msg.data == 1 and not self.flag_p:
            self.get_logger().warn("P-stop signal received, forcing stop")
            self.flag_p = True

    def qrcode_callback(self, msg: Int32):
        if self.flag_qrcode:
            return

        current_time = time.time()
        if current_time - self.last_qrcode_time < self.qrcode_cooldown:
            self.get_logger().info("QR code cooldown active, ignoring")
            return

        self.get_logger().info(f"QR code received: {msg.data}, executing avoidance")
        self.flag_qrcode = True
        self.last_qrcode_time = current_time

    def cmd_vel_resnet_callback(self, msg: Twist):
        with self.twist_lock:
            self.twist_resnet = msg
            self.last_resnet_time = time.time()

    def cmd_vel_yolo_callback(self, msg: Twist):
        with self.twist_lock:
            self.twist_yolo = msg
            self.last_yolo_time = time.time()

    def timer_callback(self):
        if self.flag_p:
            stop_twist = Twist()
            stop_twist.linear.x = 0.0
            stop_twist.angular.z = 0.0
            self.publisher.publish(stop_twist)
            return

        elif self.flag_qrcode:
            self.qrcode_action_counter += 1
            qr_twist = Twist()

            if self.qrcode_action_counter <= 3:
                qr_twist.linear.x = 0.0
                qr_twist.angular.z = 0.0
                self.publisher.publish(qr_twist)
            elif self.qrcode_action_counter <= 33:
                qr_twist.linear.x = -0.8
                qr_twist.angular.z = 5.0
                self.publisher.publish(qr_twist)
            else:
                self.flag_qrcode = False
                self.qrcode_action_counter = 0
                self.get_logger().info("QR avoidance complete, resuming normal control")

        else:
            with self.twist_lock:
                current_time = time.time()

                if current_time - self.last_yolo_time < self.timeout:
                    self.publisher.publish(self.twist_yolo)

                    if self.twist_yolo.angular.z > 0:
                        self.current_dir = -1
                    elif self.twist_yolo.angular.z < 0:
                        self.current_dir = 1

                    self.avoid_number = 0

                elif current_time - self.last_resnet_time < self.timeout:
                    self.publisher.publish(self.twist_resnet)
                    self.avoid_number = 0

                else:
                    self.avoid_number += 1

                    if self.avoid_number == 1:
                        if self.current_dir == -1:
                            self.recovery_angular_z = -0.5
                        elif self.current_dir == 1:
                            self.recovery_angular_z = 0.5
                        else:
                            self.recovery_angular_z = 0.0
                    else:
                        self.recovery_angular_z *= 4.0

                    recover_twist = Twist()
                    recover_twist.angular.z = float(self.recovery_angular_z)
                    self.publisher.publish(recover_twist)


def main(args=None):
    rclpy.init(args=args)
    node = Control_Master()

    def emergency_stop(sig, frame):
        node.get_logger().warn(">>> Interrupt signal received, forcing stop... <<<")
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0

        for _ in range(5):
            node.publisher.publish(twist)
            time.sleep(0.05)

        node.get_logger().info("Stop command sent, exiting safely")
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, emergency_stop)
    signal.signal(signal.SIGTERM, emergency_stop)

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