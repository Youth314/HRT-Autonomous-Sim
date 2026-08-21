#!/usr/bin/env python3
"""提取 lidar_slam_bag 中全部 /INSOutput 消息到 CSV。

用法（需先 source ROS 环境，见仓库 README）：
    python3 extract_ins.py <bag_root> <out_dir>

bag_root: /home/youth/HRT/bags/lidar_slam_bag
out_dir:  输出目录（建议 /home/youth/HRT/bags/lidar_slam_analysis/，仓库外）
输出：
    <out_dir>/<日期>__<bag名>.csv   每 bag 一个 CSV（时间戳 + 全字段）
    <out_dir>/manifest.csv         汇总清单（消息数/时长/平均频率）
依赖：rosbag2_py, rclpy.serialization, rosidl_runtime_py（ROS2 Humble 自带）
"""

import argparse
import csv
import glob
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPIC = '/INSOutput'
MSG_TYPE = 'ins_msgs/msg/INSOutput'

# 提取字段列表（列名 -> 消息字段路径）
FIELD_COLUMNS = [
    ('record_ns', None),  # db3 记录时间（wall clock），单独从 reader 取
    ('stamp_ns', 'header.stamp'),          # 消息自带时间戳
    ('latitude', 'latitude'),
    ('longitude', 'longitude'),
    ('altitude', 'altitude'),
    ('gnss_latitude', 'gnss_latitude'),
    ('gnss_longitude', 'gnss_longitude'),
    ('gnss_altitude', 'gnss_altitude'),
    ('gnss_heading', 'gnss_heading'),
    ('gnss_pitch', 'gnss_pitch'),
    ('rpy_roll', 'rpy_angle.roll'),
    ('rpy_pitch', 'rpy_angle.pitch'),
    ('rpy_yaw', 'rpy_angle.yaw'),
    ('av_x', 'angular_velocity.x'),
    ('av_y', 'angular_velocity.y'),
    ('av_z', 'angular_velocity.z'),
    ('lv_x', 'liner_velocity.x'),
    ('lv_y', 'liner_velocity.y'),
    ('lv_z', 'liner_velocity.z'),
    ('la_x', 'liner_acceleration.x'),
    ('la_y', 'liner_acceleration.y'),
    ('la_z', 'liner_acceleration.z'),
    ('lva_x', 'liner_velocity_accuracy.x'),
    ('lva_y', 'liner_velocity_accuracy.y'),
    ('lva_z', 'liner_velocity_accuracy.z'),
    ('lat_accuracy', 'latitude_accuracy'),
    ('lon_accuracy', 'longitude_accuracy'),
    ('alt_accuracy', 'altitude_accuracy'),
    ('roll_std', 'roll_std'),
    ('pitch_std', 'pitch_std'),
    ('yaw_std', 'yaw_std'),
    ('temperature', 'temperature'),
    ('satellite_count', 'satellite_count'),
    ('sat_position_status', 'satellite_position_status'),
    ('sat_orientation_status', 'satellite_orientation_status'),
    ('ins_gnss_age', 'ins_gnss_age'),
    ('ins_car_status', 'ins_car_status'),
    ('ins_status', 'ins_status'),
]

# 需按秒换算为纳秒的时间戳字段
STAMP_FIELDS = {'stamp_ns'}


def get_field(msg, path):
    """按点分路径取消息字段值（仅支持两层）。"""
    if '.' not in path:
        return getattr(msg, path)
    sub, leaf = path.split('.', 1)
    return getattr(getattr(msg, sub), leaf)


def iter_ins_messages(bag_dir):
    """顺序读取 bag，仅产出 /INSOutput 的 (record_ns, msg)。"""
    reader = rosbag2_py.SequentialReader()
    storage = rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3')
    converter = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr', output_serialization_format='cdr')
    reader.open(storage, converter)

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if TOPIC not in topic_types:
        return

    msg_class = get_message(MSG_TYPE)
    while reader.has_next():
        topic, data, record_time = reader.read_next()
        if topic != TOPIC:
            continue
        yield record_time, deserialize_message(data, msg_class)


def extract_bag(bag_dir, out_csv):
    """提取单个 bag 的 /INSOutput 到 CSV，返回 (消息数, 首尾时间戳)。"""
    with open(out_csv, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow([c for c, _ in FIELD_COLUMNS])

        count = 0
        first_ns = None
        last_ns = None
        for record_ns, msg in iter_ins_messages(bag_dir):
            row = []
            for col, path in FIELD_COLUMNS:
                if path is None:
                    row.append(record_ns)
                elif col in STAMP_FIELDS:
                    stamp = get_field(msg, path)
                    row.append(stamp.sec * 1_000_000_000 + stamp.nanosec)
                else:
                    row.append(get_field(msg, path))
            writer.writerow(row)
            count += 1
            if first_ns is None:
                first_ns = record_ns
            last_ns = record_ns
        return count, first_ns, last_ns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag_root', help='lidar_slam_bag 根目录')
    parser.add_argument('out_dir', help='CSV 输出目录（仓库外）')
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    manifest_path = os.path.join(args.out_dir, 'manifest.csv')
    manifest = []

    # 遍历 <bag_root>/<日期>/<bag>/metadata.yaml
    metas = sorted(glob.glob(os.path.join(args.bag_root, '*', '*', 'metadata.yaml')))
    total_msgs = 0
    for meta in metas:
        bag_dir = os.path.dirname(meta)
        date_dir = os.path.basename(os.path.dirname(bag_dir))
        bag_name = os.path.basename(bag_dir)
        out_csv = os.path.join(args.out_dir, f'{date_dir}__{bag_name}.csv')

        partial = os.path.exists(out_csv) and os.path.getsize(out_csv) > 0
        if partial:
            print(f'[skip] {date_dir}/{bag_name}: CSV 已存在（如需重跑请先删除）')
            continue

        try:
            count, first_ns, last_ns = extract_bag(bag_dir, out_csv)
        except Exception as e:  # 单个 bag 失败不中断整体
            print(f'[FAIL] {date_dir}/{bag_name}: {e}', file=sys.stderr)
            manifest.append((date_dir, bag_name, -1, 0, 0, str(e)))
            continue

        total_msgs += count
        duration_s = (last_ns - first_ns) / 1e9 if first_ns and last_ns else 0.0
        rate = count / duration_s if duration_s > 0 else 0.0
        print(f'[OK] {date_dir}/{bag_name}: {count} msgs, {duration_s:.1f}s, {rate:.1f} Hz')
        manifest.append((date_dir, bag_name, count, first_ns, last_ns, ''))

    with open(manifest_path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['date', 'bag', 'msg_count', 'first_record_ns', 'last_record_ns', 'error'])
        writer.writerows(manifest)

    print(f'\n完成：{len(manifest)} 个 bag 处理，共 {total_msgs} 条消息，清单在 {manifest_path}')


if __name__ == '__main__':
    main()