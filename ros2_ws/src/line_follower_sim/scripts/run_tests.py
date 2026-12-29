#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

SHARE = Path(get_package_share_directory('line_follower_sim'))
sys.path.insert(0, str(SHARE / 'scripts'))
from track import centerline, world  # noqa: E402

RESULTS = Path(os.environ.get('RESULTS_DIR', 'test-results')).resolve()


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Recorder(Node):
    def __init__(self):
        super().__init__('line_follower_test')
        self.poses = []
        self.frames = []
        self.states = []
        self.start_time = None
        self.stop_time = None
        self.create_subscription(Odometry, '/truth', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera', self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, '/line_follower/state', self.on_state, 100)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.poses.append((stamp(msg), p.x, p.y, yaw_of(msg.pose.pose.orientation)))

    def on_image(self, msg):
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3).copy()
        self.frames.append((stamp(msg), frame))

    def on_state(self, msg):
        data = json.loads(msg.data)
        t = data['t']
        if self.start_time is None:
            self.start_time = t
        self.states.append((t, data['state'], data['v'], data['w'], data['error']))
        if self.stop_time is None and data['state'] in ('finish', 'lost'):
            self.stop_time = t


def distance(xy, path):
    a = path[:-1]
    ab = path[1:] - a
    length2 = (ab * ab).sum(axis=1)
    errors = []
    for point in xy:
        t = ((point - a) * ab).sum(axis=1) / length2
        nearest = a + np.clip(t, 0, 1)[:, None] * ab
        errors.append(np.linalg.norm(point - nearest, axis=1).min())
    return np.array(errors)


def save(case, node):
    name = case['name']
    start = node.start_time
    poses = np.array(node.poses)
    poses = poses[poses[:, 0] >= start]
    frames = np.asarray([f for t, f in node.frames if t >= start - 1e-6])
    states = [s for s in node.states if s[0] >= start - 1e-6]
    commands = np.array([[s[0], s[2], s[3], s[4]] for s in states])
    state = node.states[-1][1]
    path = np.array(centerline(case['shape']))
    errors = distance(poses[:, 1:3], path)
    x, y, yaw = poses[-1, 1:]
    camera_x = x + 0.13 * np.cos(yaw)
    at_finish = abs(camera_x - path[-1, 0]) <= 0.065 and abs(y - path[-1, 1]) < 0.08
    if case['gap']:
        passed = state == 'lost' and abs(camera_x - case['gap'][0]) < 0.065
    else:
        passed = state == 'finish' and at_finish
    duration = node.stop_time - start
    poses[:, 0] -= start
    commands[:, 0] -= start
    # With no driving interval, measure alignment at the settled stationary pose.
    moving = errors[-1:] if duration == 0 else errors[poses[:, 0] <= duration]
    if not moving.size:
        raise RuntimeError('Не поступила одометрия за время движения')
    np.savez_compressed(
        RESULTS / f'{name}.npz',
        frames=frames,
        commands=commands,
        poses=poses,
        path=path,
        errors=errors,
        state=state,
    )
    row = [
        name,
        case['shape'],
        round(case['width'] * 1000),
        round(case['offset'] * 1000),
        state,
        int(state == 'lost'),
        round(duration, 3),
        round(moving.mean() * 1000, 2),
        round(moving.max() * 1000, 2),
        round(x, 4),
        round(y, 4),
        int(passed),
    ]
    print(
        f'{name}: {state}, {duration:.2f} с, среднее отклонение {row[7]} мм, '
        f'максимум {row[8]} мм, x={x:.3f}, y={y:.3f}',
        flush=True,
    )
    return row


def trial(case, gui):
    name = case['name']
    print(f'\n{name}: ширина {case["width"] * 1000:.0f} мм, '
          f'старт {case["offset"] * 1000:+.0f} мм', flush=True)
    RESULTS.mkdir(parents=True, exist_ok=True)
    world_path = RESULTS / f'{name}.sdf'
    world_path.write_text(world(case), encoding='utf-8')
    log_path = RESULTS / f'{name}.log'
    log = log_path.open('w')
    env = dict(os.environ, GZ_PARTITION=f'line_{os.getpid()}_{name}')

    args = [
        'ros2', 'launch', 'line_follower_sim', 'simulation.launch.py',
        f'world:={world_path}',
        f'spawn_y:={case["offset"]}',
        f'headless:={"false" if gui else "true"}',
    ]
    proc = subprocess.Popen(
        args, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
    )
    node = Recorder()
    try:
        begin = time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            if proc.poll() is not None:
                raise RuntimeError(f'launch завершился с кодом {proc.returncode}')
            elapsed = time.monotonic() - begin
            if elapsed > 75:
                raise RuntimeError('Таймаут испытания')
            if node.start_time is None:
                if elapsed > 45:
                    raise RuntimeError('Не поступили команды управления')
                continue
            if not node.poses:
                continue
            sim_now = node.poses[-1][0]
            if node.stop_time is not None and sim_now > node.stop_time + 0.6:
                tail = [p for p in node.poses if p[0] > node.stop_time + 0.3]
                if len(tail) >= 3 and max(
                    math.hypot(p[1] - tail[0][1], p[2] - tail[0][2]) for p in tail
                ) <= 0.001:
                    break
            if node.stop_time is None and sim_now - node.start_time > 30:
                raise RuntimeError('Движение длится больше 30 с без остановки')
        return save(case, node)
    except Exception:
        log.flush()
        print('--- хвост лога ---')
        print(log_path.read_text(errors='replace')[-3500:])
        raise
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        log.close()
        time.sleep(0.5)


def main():
    cases = json.loads((SHARE / 'config' / 'cases.json').read_text())
    by_name = {c['name']: c for c in cases}
    parser = argparse.ArgumentParser(description='Испытания робота в Gazebo Harmonic')
    parser.add_argument('cases', nargs='*', help=', '.join(by_name))
    parser.add_argument('--gui', action='store_true', help='Показать окно Gazebo')
    args = parser.parse_args()
    if set(args.cases) - by_name.keys():
        parser.error('Доступные сцены: ' + ', '.join(by_name))
    RESULTS.mkdir(parents=True, exist_ok=True)
    results_csv = RESULTS / 'results.csv'
    passed = True
    with results_csv.open('w', newline='') as output:
        writer = csv.writer(output)
        writer.writerow([
            'case', 'shape', 'width_mm', 'offset_mm', 'state', 'losses', 'time_s',
            'mean_mm', 'max_mm', 'end_x_m', 'end_y_m', 'passed',
        ])
        output.flush()
        rclpy.init(args=[])
        try:
            for name in (args.cases or by_name):
                row = trial(by_name[name], args.gui)
                writer.writerow(row)
                output.flush()
                passed = passed and bool(row[-1])
        finally:
            rclpy.try_shutdown()
    if not passed:
        raise SystemExit(f'Есть отклонения от ожидаемого результата. См. {results_csv}')


if __name__ == '__main__':
    main()
