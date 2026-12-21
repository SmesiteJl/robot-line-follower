import argparse
import csv
import json
import os
import signal
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist

from line_bot.driver import Driver
from line_bot.track import centerline, world


ROOT = Path(__file__).parent
DATA = ROOT / 'line_bot'
RESULTS = ROOT / 'results'


def scene(case, path):
    sdf = ET.fromstring(world(case))
    model = ET.parse(DATA / 'robot.sdf').find('model')
    ET.SubElement(model, 'pose').text = f"0 {case['offset']} 0 0 0 0"
    sdf.find('world').append(model)
    ET.ElementTree(sdf).write(path, encoding='utf-8')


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
    frames = np.asarray(node.frames)
    commands = np.array(node.samples)
    start = commands[0, 0]
    poses = np.array(node.poses)
    poses = poses[poses[:, 0] >= start]
    path = np.array(centerline(case['shape']))
    state = node.controller.state
    errors = distance(poses[:, 1:3], path)
    x, y, yaw = poses[-1, 1:]
    camera_x = x + 0.13 * np.cos(yaw)
    at_finish = abs(camera_x - path[-1, 0]) <= 0.065 and abs(y - path[-1, 1]) < 0.08
    if case['gap']:
        passed = state == 'lost' and abs(camera_x - case['gap'][0]) < 0.065
    else:
        passed = state == 'finish' and at_finish
    commands[:, 0] -= start
    poses[:, 0] -= start
    duration = node.stop_time - start
    moving = errors[poses[:, 0] <= duration]
    np.savez_compressed(RESULTS / f'{name}.npz', frames=frames, commands=commands,
                        poses=poses, path=path, errors=errors, state=state)
    row = [name, case['shape'], round(case['width'] * 1000), round(case['offset'] * 1000),
           state, int(state == 'lost'), round(duration, 3), round(moving.mean() * 1000, 2),
           round(moving.max() * 1000, 2), round(x, 4), round(y, 4), int(passed)]
    print(f'{name}: {state}, {duration:.2f} с, среднее отклонение {row[7]} мм, '
          f'максимум {row[8]} мм, x={x:.3f}, y={y:.3f}', flush=True)
    return row


def trial(case, gui):
    name = case['name']
    print(f'\n{name}: ширина {case["width"]*1000:.0f} мм, старт {case["offset"]*1000:+.0f} мм', flush=True)
    path = RESULTS / f'{name}.sdf'
    scene(case, path)
    sim = ['gz', 'sim', '-r']
    if not gui:
        sim += ['-s', '--headless-rendering']
    bridge = ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
              '/camera@sensor_msgs/msg/Image[gz.msgs.Image',
              '/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
              '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist']
    env = dict(os.environ, GZ_PARTITION=f'line_{os.getpid()}_{name}')
    processes = []
    node = Driver()
    try:
        with (RESULTS / f'{name}.log').open('w') as log:
            for args in (bridge, sim + [str(path)]):
                processes.append(subprocess.Popen(args, env=env, stdout=log, stderr=log, start_new_session=True))
            node.drive(processes)
        return save(case, node)
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
        node.destroy_node()
        for proc in processes:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in processes:
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()


def main():
    cases = json.loads((DATA / 'cases.json').read_text())
    by_name = {c['name']: c for c in cases}
    parser = argparse.ArgumentParser(description='Испытания робота в Gazebo Harmonic')
    parser.add_argument('cases', nargs='*', help=', '.join(by_name))
    parser.add_argument('--gui', action='store_true', help='Показать окно Gazebo')
    args = parser.parse_args()
    if set(args.cases) - by_name.keys():
        parser.error('Доступные сцены: ' + ', '.join(by_name))
    RESULTS.mkdir(exist_ok=True)
    rclpy.init(args=[])
    try:
        rows = [trial(by_name[name], args.gui) for name in (args.cases or by_name)]
    finally:
        rclpy.try_shutdown()
    with (RESULTS / 'results.csv').open('w', newline='') as output:
        writer = csv.writer(output)
        writer.writerow(['case', 'shape', 'width_mm', 'offset_mm', 'state', 'losses', 'time_s',
                         'mean_mm', 'max_mm', 'end_x_m', 'end_y_m', 'passed'])
        writer.writerows(rows)
    if not all(row[-1] for row in rows):
        raise SystemExit('Есть отклонения от ожидаемого результата. См. results/results.csv')


if __name__ == '__main__':
    main()
