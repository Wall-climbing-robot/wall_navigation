#!/usr/bin/env python3
"""Read an existing ground rosbag2 recording without a ROS node or publishing.

Requires Humble, numpy and rosbag2_py. Report uses acquisition timestamps.
TF static transforms are read from the bag, never guessed from a robot model.
"""
import argparse
from collections import deque
import csv
from pathlib import Path
import sys

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'pb2025_nav_bringup/scripts'))
from ground_guard import matrix, seconds, xyz
from ground_safety import Envelope


def records(folder, storage_id, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=folder, storage_id=storage_id),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic in types:
            yield topic, deserialize_message(data, types[topic]), timestamp * 1e-9


def transforms(folder, storage_id):
    links = {}
    for _, msg, _ in records(folder, storage_id, {'/tf_static'}):
        for t in msg.transforms:
            child = t.child_frame_id
            p = t.transform.translation
            m = np.eye(4)
            m[:3, :3] = matrix(t.transform.rotation)
            m[:3, 3] = p.x, p.y, p.z
            links[child] = (t.header.frame_id, m)
    return links


def mount(links, name):
    result = np.eye(4)
    visited = set()
    while name != 'base_footprint':
        if name not in links or name in visited:
            raise ValueError(f'No static transform from {name} to base_footprint')
        visited.add(name)
        name, m = links[name]
        result = m @ result
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('--storage', default='sqlite3')
    parser.add_argument('--out', default='ground-audit.csv')
    args = parser.parse_args()
    links = transforms(args.bag, args.storage)
    body = Envelope([.265, .265, .2, .2], .035)
    names = ['/cmd_vel_controller', '/ground_cmd', '/cmd_vel']
    latest = {topic: ('', '', '') for topic in names}
    raw = '/livox/lidar/pointcloud'
    odom = None
    last_cloud = None
    samples = 0
    floor_history = deque(maxlen=8)
    with open(args.out, 'x', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        columns = ['lidar_stamp', 'gap_ms', 'odom_age_ms', 'raw_front', 'raw_left',
                   'raw_right', 'raw_rear', 'rear_floor_seen', 'terrain_points', 'terrain_age_ms']
        for name in names:
            columns.extend([name + key for key in ('_v', '_w', '_age_ms')])
        writer.writerow(columns)
        terrain_count, terrain_stamp = '', None
        for name, msg, received in records(args.bag, args.storage,
                                           {raw, '/lidar_odometry', '/terrain_map', *names}):
            if name in latest:
                latest[name] = (msg.linear.x, msg.angular.z, received)
            elif name == '/lidar_odometry':
                odom = seconds(msg.header.stamp)
            elif name == '/terrain_map':
                terrain_count = msg.width * msg.height
                terrain_stamp = seconds(msg.header.stamp)
            elif name == raw:
                t = seconds(msg.header.stamp)
                tf = mount(links, msg.header.frame_id)
                pts = xyz(msg) @ tf[:3, :3].T + tf[:3, 3]
                pts = pts[np.isfinite(pts).all(axis=1)]
                x, y, z = pts.T
                near = ((np.abs(x) <= .75) & (np.abs(y) <= .70) &
                        (z >= .035) & (z <= .50))
                counts = [int((near & mask).sum()) for mask in (
                    (x > .265) & (np.abs(y) < .30), (y > .20) & (np.abs(x) < .35),
                    (y < -.20) & (np.abs(x) < .35), (x < -.265) & (np.abs(y) < .30))]
                # Approximate visibility on stationary calibration recordings.
                # Do not use this diagnostic as a clearance signal in motion.
                floor_history.append((t, pts[(np.abs(z) < .0245) & (x < -.265), :2]))
                floor = np.vstack([f for ts, f in floor_history if 0 <= t-ts <= .18])
                row = [t, '' if last_cloud is None else 1000*(t-last_cloud),
                       '' if odom is None else 1000*(t-odom), *counts,
                       int(body.rear_seen(floor, .10)), terrain_count,
                       '' if terrain_stamp is None else 1000*(t-terrain_stamp)]
                for key in names:
                    v, w, ts = latest[key]
                    row.extend([v, w, '' if ts == '' else 1000*(received-ts)])
                writer.writerow(row)
                last_cloud = t
                samples += 1
    if samples == 0:
        raise SystemExit('Missing /livox/lidar/pointcloud. No coverage conclusion possible.')
    print(f'{samples} raw frames processed. Counts are diagnostic only, not proof of coverage.')


if __name__ == '__main__':
    main()
