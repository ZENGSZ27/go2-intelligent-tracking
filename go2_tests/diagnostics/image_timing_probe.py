"""Independent read-only image receiver; records metadata without decoding pixels."""
import argparse
import csv
import json
from pathlib import Path
import signal
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--duration-sec', type=float, default=120.)
    args = parser.parse_args()
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('v1_independent_image_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stopped = [False]
    signal.signal(signal.SIGTERM, lambda *_: stopped.__setitem__(0, True))
    samples = []
    publisher_count = 0
    try:
        with output.open('w', newline='', buffering=1) as handle:
            writer = csv.writer(handle)
            writer.writerow(['receive_monotonic', 'stamp_sec', 'stamp_nanosec', 'bytes'])

            def receive(image):
                stamp = (image.header.stamp.sec, image.header.stamp.nanosec)
                now = time.monotonic()
                samples.append((now, *stamp))
                writer.writerow([f'{now:.9f}', *stamp, len(image.data)])

            subscription = node.create_subscription(Image, '/camera/image_raw', receive,
                                                    qos_profile_sensor_data)
            deadline = time.monotonic() + args.duration_sec
            while not stopped[0] and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.05)
                publisher_count = max(publisher_count, node.count_publishers('/camera/image_raw'))
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    metadata = {'samples': len(samples), 'publishers_seen': publisher_count,
                'valid_observation': publisher_count > 0 and len(samples) > 1,
                'max_receive_gap_ms': max(((b[0]-a[0])*1000 for a,b in
                                          zip(samples, samples[1:])), default=None)}
    output.with_suffix('.json').write_text(json.dumps(metadata, indent=2))
    return 0 if metadata['valid_observation'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
