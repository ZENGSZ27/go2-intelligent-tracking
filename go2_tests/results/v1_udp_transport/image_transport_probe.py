import array
import json
import os
import subprocess
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

rclpy.init()
node = Node('image_transport_probe_' + ('pub' if '--publisher' in sys.argv else 'sub'))
if '--publisher' in sys.argv:
    pub = node.create_publisher(Image, '/v1_transport_probe/image', qos_profile_sensor_data)
    msg = Image(height=720, width=1280, encoding='rgb8', step=3840,
                data=array.array('B', [0]) * (1280 * 720 * 3))
    seq = [0]
    def send():
        seq[0] += 1
        msg.header.stamp.sec = seq[0]
        pub.publish(msg)
    node.create_timer(0.05, send)
    end = time.monotonic() + 13.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
else:
    start = time.monotonic()
    arrivals, sequences = [], []
    def receive(msg):
        now = time.monotonic()
        if start + 2 <= now <= start + 12:
            arrivals.append(now)
            sequences.append(msg.header.stamp.sec)
    node.create_subscription(Image, '/v1_transport_probe/image', receive, qos_profile_sensor_data)
    child = subprocess.Popen([sys.executable, '-s', __file__, '--publisher'],
                             stdout=subprocess.DEVNULL)
    try:
        while time.monotonic() < start + 12:
            rclpy.spin_once(node, timeout_sec=0.01)
        gaps = [b-a for a,b in zip([start+2]+arrivals, arrivals+[start+12])]
        print(json.dumps({'profile': os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', 'default'),
                          'samples': len(arrivals), 'expected_samples': 200,
                          'missing_sequence_numbers': sum(max(0,b-a-1) for a,b in zip(sequences,sequences[1:])),
                          'max_gap_ms': round(max(gaps)*1000,3)}), flush=True)
    finally:
        if child.poll() is None: child.terminate()
        child.wait(timeout=5)
node.destroy_node()
rclpy.shutdown()
