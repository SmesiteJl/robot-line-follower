#!/usr/bin/env python3
import json

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')

        self.declare_parameter('camera_topic', '/camera')
        self.declare_parameter('cmd_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('state_topic', '/line_follower/state')
        self.declare_parameter('green_threshold', 110)
        self.declare_parameter('finish_width', 128)
        self.declare_parameter('finish_rows', 40)
        self.declare_parameter('lost_min_pixels', 24)
        self.declare_parameter('roi_top', 36)
        self.declare_parameter('roi_bottom', 44)
        self.declare_parameter('pixel_size', 0.0015)
        self.declare_parameter('lookahead', 0.13)
        self.declare_parameter('max_speed', 0.28)
        self.declare_parameter('turn_slowdown', 0.07)
        self.declare_parameter('start_delay', 0.25)

        self.green_threshold = self.get_parameter('green_threshold').value
        self.finish_width = self.get_parameter('finish_width').value
        self.finish_rows = self.get_parameter('finish_rows').value
        self.lost_min_pixels = self.get_parameter('lost_min_pixels').value
        self.roi_top = self.get_parameter('roi_top').value
        self.roi_bottom = self.get_parameter('roi_bottom').value
        self.pixel_size = self.get_parameter('pixel_size').value
        self.lookahead = self.get_parameter('lookahead').value
        self.max_speed = self.get_parameter('max_speed').value
        self.turn_slowdown = self.get_parameter('turn_slowdown').value
        self.start_delay = self.get_parameter('start_delay').value

        self.state = 'drive'
        self.last_print = -1.0
        self.subscriber_seen = None

        self.cmd_pub = self.create_publisher(
            TwistStamped, self.get_parameter('cmd_topic').value, 10)
        self.state_pub = self.create_publisher(
            String, self.get_parameter('state_topic').value, 50)
        self.subscription = self.create_subscription(
            Image,
            self.get_parameter('camera_topic').value,
            self.on_image,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            'Узел следования по линии запущен, ожидаю контроллер и камеру')

    def step(self, frame):
        if self.state != 'drive':
            return self.state, 0.0, 0.0, 0.0

        dark = frame[:, :, 1] < self.green_threshold

        widths = np.count_nonzero(dark, axis=1)
        if np.count_nonzero(widths >= self.finish_width) >= self.finish_rows:
            self.state = 'finish'
            return self.state, 0.0, 0.0, 0.0

        columns = np.nonzero(dark[self.roi_top:self.roi_bottom])[1]
        if columns.size < self.lost_min_pixels:
            self.state = 'lost'
            return self.state, 0.0, 0.0, 0.0

        error = (79.5 - float(columns.mean())) * self.pixel_size
        curvature = 2.0 * error / (self.lookahead ** 2 + error ** 2)
        v = self.max_speed / (1.0 + self.turn_slowdown * abs(curvature))
        w = v * curvature
        return self.state, v, w, error

    def on_image(self, msg):
        if self.cmd_pub.get_subscription_count() == 0:
            self.subscriber_seen = None
            return

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.subscriber_seen is None:
            self.subscriber_seen = t
        if t - self.subscriber_seen < self.start_delay:
            return

        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3)
        state, v, w, error = self.step(frame)

        command = TwistStamped()
        command.header.stamp = msg.header.stamp
        command.header.frame_id = 'base_link'
        command.twist.linear.x = float(v)
        command.twist.angular.z = float(w)
        self.cmd_pub.publish(command)

        payload = json.dumps({
            't': t,
            'state': state,
            'v': float(v),
            'w': float(w),
            'error': float(error),
        })
        self.state_pub.publish(String(data=payload))

        if t - self.last_print >= 0.4 or (state != 'drive' and self.last_print != -2.0):
            strip = frame[40, :, 1].reshape(40, 4).mean(axis=1)
            view = ''.join('#' if x < self.green_threshold else '.' for x in strip)
            self.get_logger().info(
                f'{t:5.2f} с  [{view}]  {v:.2f} м/с  {w:+.2f} рад/с  {state}')
            self.last_print = t if state == 'drive' else -2.0


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
