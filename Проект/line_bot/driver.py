from math import atan2, hypot
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .control import Controller


def seconds(msg):
    stamp = msg.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


class Driver(Node):
    def __init__(self):
        super().__init__('line_driver')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Image, '/camera', self.camera, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/truth', self.odometry, qos_profile_sensor_data)
        self.controller = Controller()
        self.poses = []
        self.samples = []
        self.frames = []
        self.stop_time = None
        self.last_frame = None
        self.last_print = -1

    def odometry(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.poses.append((seconds(msg), p.x, p.y, yaw))

    def camera(self, msg):
        if not self.poses or self.cmd.get_subscription_count() == 0:
            return
        self.last_frame = monotonic()
        t = seconds(msg)
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        state, v, w, error = self.controller.step(frame)
        command = Twist()
        command.linear.x = v
        command.angular.z = w
        self.cmd.publish(command)
        self.frames.append(frame)
        self.samples.append((t, v, w, error))
        if state != 'drive' and self.stop_time is None:
            self.stop_time = t
        if t - self.last_print >= 0.4 or t == self.stop_time:
            strip = frame[40, :, 1].reshape(40, 4).mean(axis=1)
            view = ''.join('█' if x < 110 else '·' for x in strip)
            print(f'{t - self.samples[0][0]:5.2f} с  [{view}]  {v:.2f} м/с  {w:+.2f} рад/с  {state}', flush=True)
            self.last_print = t

    def drive(self, processes):
        started = monotonic()
        while True:
            rclpy.spin_once(self, timeout_sec=0.1)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('Остановился Gazebo или мост ROS')
            if self.last_frame is None:
                if monotonic() - started > 35:
                    raise RuntimeError('Нет данных камеры, одометрии или соединения с приводом')
                continue
            if monotonic() - self.last_frame > 2:
                raise RuntimeError('Камера перестала передавать кадры')
            t = self.samples[-1][0]
            if t - self.samples[0][0] > 30 or monotonic() - started > 90:
                raise RuntimeError('Превышено время заезда')
            if self.stop_time is not None and t > self.stop_time + 0.6:
                tail = [(x, y) for stamp, x, y, _ in self.poses if stamp > self.stop_time + 0.3]
                if len(tail) < 3 or max(hypot(x-tail[0][0], y-tail[0][1]) for x, y in tail) > 0.001:
                    raise RuntimeError('Не подтверждена остановка по координатам Gazebo')
                return
