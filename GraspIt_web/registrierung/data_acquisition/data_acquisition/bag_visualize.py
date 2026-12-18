#!/usr/bin/env python3
"""Visually verify what a recorded ros2 bag actually contains: plot joint-position
and twist trajectories over time, and dump sample frames from any camera topic —
so you can look at the data instead of trusting it blindly.

Usage:
    ros2 run data_acquisition bag_visualize <bag_dir> [-o output_dir] [--frames N]

Output: a directory of .png trajectory plots (one per JointState/TwistStamped
topic) and, per CompressedImage topic, a subfolder of evenly-spaced sample
frames decoded and re-saved as .png for direct viewing.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rosbag2_py

from data_acquisition.bag_to_npy import read_bag

JOINT_STATE_TYPE = 'sensor_msgs/msg/JointState'
TWIST_STAMPED_TYPE = 'geometry_msgs/msg/TwistStamped'
COMPRESSED_IMAGE_TYPE = 'sensor_msgs/msg/CompressedImage'
VISUALIZABLE_TYPES = {JOINT_STATE_TYPE, TWIST_STAMPED_TYPE, COMPRESSED_IMAGE_TYPE}


def get_topic_types(bag_path: str, storage_id: str) -> dict:
    """Topic name -> type, read from bag metadata only (no message deserialization).
    Used to skip topics we have no visualizer for before doing any real work — a
    raw/uncompressed Image topic can be gigabytes; there's no reason to decode it
    just to discover afterwards that nothing will be done with it."""
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id)
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, rosbag2_py.ConverterOptions('', ''))
    return {t.name: t.type for t in reader.get_all_topics_and_types()}


def _safe_name(topic: str) -> str:
    return topic.strip('/').replace('/', '_')


def plot_joint_states(topic: str, entry: dict, output_dir: Path) -> Path:
    messages = entry['messages']
    joint_names = messages[0].get('name') or []
    t0 = entry['timestamps'][0]
    times = entry['timestamps'] - t0

    fig, ax = plt.subplots(figsize=(10, 5))
    for i, name in enumerate(joint_names):
        positions = [m['position'][i] if i < len(m.get('position') or []) else float('nan') for m in messages]
        ax.plot(times, positions, label=name)
    ax.set_xlabel('time (s)')
    ax.set_ylabel('position (rad)')
    ax.set_title(f'{topic} — joint trajectory ({len(messages)} msgs)')
    ax.legend(fontsize='small')
    ax.grid(True, alpha=0.3)

    out_path = output_dir / f'{_safe_name(topic)}_trajectory.png'
    fig.savefig(out_path, dpi=120, bbox_inches='tight')
    plt.close(fig)
    return out_path


def plot_twist(topic: str, entry: dict, output_dir: Path) -> Path:
    messages = entry['messages']
    t0 = entry['timestamps'][0]
    times = entry['timestamps'] - t0

    fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for ax, field in zip(axes, ['linear', 'angular']):
        for comp in ['x', 'y', 'z']:
            values = [m.get('twist', {}).get(field, {}).get(comp, 0.0) for m in messages]
            ax.plot(times, values, label=comp)
        ax.set_ylabel(field)
        ax.legend(fontsize='small')
        ax.grid(True, alpha=0.3)
    axes[-1].set_xlabel('time (s)')
    fig.suptitle(f'{topic} — twist over time ({len(messages)} msgs)')

    out_path = output_dir / f'{_safe_name(topic)}_twist.png'
    fig.savefig(out_path, dpi=120, bbox_inches='tight')
    plt.close(fig)
    return out_path


def dump_sample_frames(topic: str, entry: dict, output_dir: Path, n_frames: int) -> Path:
    messages = entry['messages']
    n = len(messages)
    indices = list(range(n)) if n <= n_frames else \
        sorted({round(i * (n - 1) / (n_frames - 1)) for i in range(n_frames)})

    frame_dir = output_dir / _safe_name(topic)
    frame_dir.mkdir(parents=True, exist_ok=True)
    skipped = 0
    for idx in indices:
        data = messages[idx].get('data')
        if data is None:
            continue
        # Decode the actual bytes rather than trust the message's `format` field —
        # compressed_image_transport sets it to e.g. "rgb8; jpeg compressed bgr8"
        # (original pixel encoding, then the real compression after a semicolon),
        # which a naive split/label approach gets backwards. Decoding + always
        # writing PNG sidesteps that entirely and guarantees a viewable file.
        img = cv2.imdecode(np.frombuffer(bytes(data), dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            skipped += 1
            continue
        cv2.imwrite(str(frame_dir / f'frame_{idx:05d}.png'), img)
    if skipped:
        print(f'  ({skipped} frame(s) on {topic} could not be decoded — '
              f'likely a non-standard transport like compressedDepth, skipped)')
    return frame_dir


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag_dir', help='Path to a ros2 bag directory (the one containing metadata.yaml)')
    parser.add_argument('-o', '--output', help='Output directory (default: <bag_dir>_visualize)')
    parser.add_argument('--frames', type=int, default=6, help='Sample frames per camera topic (default: 6)')
    parser.add_argument('--storage-id', default='sqlite3', help='rosbag2 storage plugin (default: sqlite3)')
    args = parser.parse_args()

    output_dir = Path(args.output) if args.output else Path(args.bag_dir.rstrip('/') + '_visualize')
    output_dir.mkdir(parents=True, exist_ok=True)

    all_types = get_topic_types(args.bag_dir, args.storage_id)
    relevant_topics = [name for name, t in all_types.items() if t in VISUALIZABLE_TYPES]
    skipped_topics = {name: t for name, t in all_types.items() if t not in VISUALIZABLE_TYPES}

    data = read_bag(args.bag_dir, topic_filter=relevant_topics, storage_id=args.storage_id)

    print(f"{'topic':<45} {'type':<35} result")
    print('-' * 100)
    for topic, msg_type in sorted(skipped_topics.items()):
        print(f"{topic:<45} {msg_type:<35} (no visualizer for this type, not read)")
    for topic, entry in sorted(data.items()):
        msg_type = entry['type']
        if not entry['messages']:
            print(f"{topic:<45} {msg_type:<35} (no messages, skipped)")
            continue
        if msg_type == JOINT_STATE_TYPE:
            out = plot_joint_states(topic, entry, output_dir)
            print(f"{topic:<45} {msg_type:<35} -> {out.name}")
        elif msg_type == TWIST_STAMPED_TYPE:
            out = plot_twist(topic, entry, output_dir)
            print(f"{topic:<45} {msg_type:<35} -> {out.name}")
        elif msg_type == COMPRESSED_IMAGE_TYPE:
            out = dump_sample_frames(topic, entry, output_dir, args.frames)
            print(f"{topic:<45} {msg_type:<35} -> {out.name}/ ({min(args.frames, len(entry['messages']))} frames)")

    print(f'\nAll outputs written to {output_dir}')


if __name__ == '__main__':
    main()
