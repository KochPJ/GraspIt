#!/usr/bin/env python3
"""Dump a ros2 bag into a plain-Python/numpy dict, saved as a single .npy file.

Usage:
    ros2 run data_acquisition bag_to_npy <bag_dir> [-o out.npy] [--topics /joint_states ...]

Output (load with `np.load(path, allow_pickle=True).item()`):
    {
      "<topic_name>": {
        "type": "sensor_msgs/msg/JointState",
        "timestamps": np.ndarray[float64],   # bag receive time, seconds since epoch
        "messages": [ {field: value, ...}, ... ],  # one dict per message, in order
      },
      ...
    }

Message fields are converted via rosidl_runtime_py, so nested messages become
nested dicts/lists. Byte-array fields (e.g. CompressedImage.data) are converted
to np.uint8 arrays instead of being left as lists of ints.
"""
import argparse
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

# Field names that hold raw byte buffers (image/compressed-image data) and should
# be stored as compact np.uint8 arrays rather than plain Python lists of ints.
BYTE_ARRAY_FIELDS = {'data'}


def _compact_byte_fields(obj):
    if isinstance(obj, dict):
        return {
            k: (np.asarray(v, dtype=np.uint8) if k in BYTE_ARRAY_FIELDS and isinstance(v, list)
                else _compact_byte_fields(v))
            for k, v in obj.items()
        }
    if isinstance(obj, list):
        return [_compact_byte_fields(v) for v in obj]
    return obj


def read_bag(bag_path: str, topic_filter=None, storage_id: str = 'sqlite3') -> dict:
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    result = {
        name: {'type': type_map[name], 'timestamps': [], 'messages': []}
        for name in type_map
        if topic_filter is None or name in topic_filter
    }

    while reader.has_next():
        topic, raw, stamp_ns = reader.read_next()
        entry = result.get(topic)
        if entry is None:
            continue
        msg_type = get_message(entry['type'])
        msg = deserialize_message(raw, msg_type)
        record = _compact_byte_fields(dict(message_to_ordereddict(msg)))
        entry['timestamps'].append(stamp_ns / 1e9)
        entry['messages'].append(record)

    for entry in result.values():
        entry['timestamps'] = np.asarray(entry['timestamps'], dtype=np.float64)

    return result


def print_summary(data: dict):
    print(f"{'topic':<45} {'type':<40} count")
    print('-' * 95)
    for name, entry in sorted(data.items()):
        print(f"{name:<45} {entry['type']:<40} {len(entry['messages'])}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag_dir', help='Path to a ros2 bag directory (the one containing metadata.yaml)')
    parser.add_argument('-o', '--output', help='Output .npy path (default: <bag_dir>.npy)')
    parser.add_argument('--topics', nargs='*', default=None, help='Only include these topics (default: all)')
    parser.add_argument('--storage-id', default='sqlite3', help='rosbag2 storage plugin (default: sqlite3)')
    parser.add_argument('--summary-only', action='store_true', help='Print per-topic message counts, do not write .npy')
    args = parser.parse_args()

    data = read_bag(args.bag_dir, topic_filter=args.topics, storage_id=args.storage_id)
    print_summary(data)

    if args.summary_only:
        return

    output = args.output or str(Path(args.bag_dir.rstrip('/')).with_suffix('.npy'))
    np.save(output, data, allow_pickle=True)
    print(f'\nSaved to {output}')


if __name__ == '__main__':
    main()
