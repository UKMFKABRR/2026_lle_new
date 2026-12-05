#!/usr/bin/env python3
"""Convert every topic of a ROS 2 bag (rosbag2, sqlite3 or mcap) to one CSV file per topic.

ROS 2 replacement for the ROS 1 bag_to_csv.py (which used bagpy on .bag files).

    ros2 run lle_driver bag_to_csv.py <bag_dir> [-o out_dir] [--tz Asia/Kuala_Lumpur]

The Time column is seconds since the first message of the topic.
"""
import argparse
import csv
import os

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

DROP = ('header.frame_id', 'header.stamp.sec', 'header.stamp.nanosec', 'layout.dim',
        'layout.data_offset')


def flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        key = f'{prefix}{k}'
        if isinstance(v, dict):
            out.update(flatten(v, key + '.'))
        else:
            out[key] = v
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('-o', '--out-dir', default=None)
    args = ap.parse_args()
    out_dir = args.out_dir or os.path.basename(os.path.normpath(args.bag)) + '_csv'
    os.makedirs(out_dir, exist_ok=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    print('Found topics:', list(types))

    files, writers, t0 = {}, {}, {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg = deserialize_message(data, get_message(types[topic]))
        row = {k: v for k, v in flatten(message_to_ordereddict(msg)).items() if k not in DROP}
        t0.setdefault(topic, stamp)
        row = {'Time': (stamp - t0[topic]) * 1e-9, **row}
        if topic not in writers:
            path = os.path.join(out_dir, topic.strip('/').replace('/', '_') + '.csv')
            files[topic] = open(path, 'w', newline='')
            writers[topic] = csv.DictWriter(files[topic], fieldnames=list(row))
            writers[topic].writeheader()
        writers[topic].writerow(row)
    for f in files.values():
        f.close()
        print(f'Saved {f.name}')
    print('All done! CSV files are in:', os.path.abspath(out_dir))


if __name__ == '__main__':
    main()
