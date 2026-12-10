import json
import statistics
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from iir_vision_rknn.annotate import decode_jpeg
from iir_vision_rknn.backends import RknnBackend, load_labels
from iir_vision_rknn.preprocess import letterbox

rclpy.init()
node = Node('wp4_hybrid_camera_probe')
latest = []
node.create_subscription(CompressedImage, '/image_raw/compressed', lambda msg: latest.__setitem__(slice(None), [msg]), qos_profile_sensor_data)
labels, _ = load_labels('/opt/iir/models/current/labels.txt')
backend = RknnBackend('/tmp/wp4-yolov8n-hybrid-candidate.rknn', labels)
rows = []
seen = None
try:
    for index in range(101):
        deadline = time.monotonic() + 5.0
        while (not latest or (latest[0].header.stamp.sec, latest[0].header.stamp.nanosec) == seen):
            if time.monotonic() >= deadline:
                raise RuntimeError('Timed out waiting for a distinct camera frame')
            rclpy.spin_once(node, timeout_sec=0.05)
        msg = latest[0]
        seen = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        image = decode_jpeg(bytes(msg.data))
        prepared, _, _, _ = letterbox(image, 640)
        started = time.monotonic()
        outputs = backend._runtime.inference(inputs=[np.expand_dims(prepared, axis=0)])
        elapsed_ms = (time.monotonic() - started) * 1000
        if outputs is None:
            raise RuntimeError('RKNN inference returned no outputs')
        nonfinite = sum(int((~np.isfinite(output)).sum()) for output in outputs)
        if nonfinite:
            raise RuntimeError(f'Frame {index} returned {nonfinite} non-finite values')
        rows.append({'index': index, 'stamp': seen, 'npu_ms': elapsed_ms, 'nonfinite': nonfinite})
    samples = sorted(row['npu_ms'] for row in rows[1:])
    result = {'rows': rows, 'samples': len(samples), 'mean_ms': statistics.mean(samples),
              'p95_ms': samples[94], 'max_ms': max(samples),
              'fps': 1000 / statistics.mean(samples)}
    Path('/tmp/wp4-hybrid-camera-100.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({key: value for key, value in result.items() if key != 'rows'}))
finally:
    backend.release()
    node.destroy_node()
    rclpy.shutdown()
