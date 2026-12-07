"""Verify capture-only archiving with the existing ROS response contract.
验证纯抓拍归档遵循现有 ROS 响应契约。
"""

import json
from pathlib import Path
from types import SimpleNamespace
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from iir_interfaces.srv import InspectionCapture

from iir_vision_rknn.archive import CaptureArchive
from iir_vision_rknn.node import InspectionVisionNode


def test_passthrough_archives_the_shared_jpeg_without_inference(tmp_path):
    """Keep the camera bytes and patrol metadata without creating detections.
    保留相机字节和巡逻元数据，不生成检测项。
    """
    class CaptureOnly:
        name = 'passthrough'

        def infer(self, _image):
            raise AssertionError('capture-only mode must not run inference')

    image = np.zeros((24, 32, 3), dtype=np.uint8)
    jpeg = cv2.imencode('.jpg', image)[1].tobytes()
    node = InspectionVisionNode.__new__(InspectionVisionNode)
    node._latest_frame = {'data': jpeg, 'stamp_ns': 1, 'frame_id': 'camera'}
    node._frame_age_s = lambda _frame: 0.0
    node._max_image_age_s = 1.0
    node._backend = CaptureOnly()
    node._archive = CaptureArchive(str(tmp_path))
    node._display_names = {}
    node._allow_labels = set()
    node._jpeg_quality = 90
    node.get_logger = lambda: SimpleNamespace(error=lambda _message: None)

    ok, _message, payload = node._run_capture('waypoint-1', 'patrol', True)

    assert ok
    result, detections, _frame = payload
    assert detections == []
    assert result['backend'] == 'passthrough'
    assert result['inspection_point'] == 'waypoint-1'
    assert result['source'] == 'patrol'
    assert result['defects'] == []
    assert Path(result['image_path']).read_bytes() == jpeg
    assert result['annotated_path'] == ''
    metadata = json.loads((tmp_path / (result['capture_id'] + '.json')).read_text())
    assert metadata['capture_id'] == result['capture_id']
    assert metadata['inspection_point'] == 'waypoint-1'
    assert metadata['source'] == 'patrol'


def test_ros_capture_service_archives_a_shared_camera_frame(tmp_path):
    """Exercise the real ROS subscription and capture service without a model.
    不加载模型，验证真实 ROS 订阅与抓拍服务。
    """
    rclpy.init(args=['--ros-args', '-p', f'capture_dir:={tmp_path}'])
    vision = InspectionVisionNode()
    client_node = Node('capture_only_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(vision)
    executor.add_node(client_node)
    try:
        publisher = client_node.create_publisher(
            CompressedImage, '/image_raw/compressed', qos_profile_sensor_data)
        client = client_node.create_client(InspectionCapture, '/inspection/capture')
        frame = CompressedImage()
        frame.format = 'jpeg'
        frame.header.frame_id = 'camera_link'
        jpeg = cv2.imencode('.jpg', np.zeros((24, 32, 3), dtype=np.uint8))[1].tobytes()
        frame.data = jpeg
        deadline = time.monotonic() + 5.0
        while (publisher.get_subscription_count() < 1 or not client.service_is_ready()
               or vision._latest_frame is None):
            assert time.monotonic() < deadline
            frame.header.stamp = client_node.get_clock().now().to_msg()
            publisher.publish(frame)
            executor.spin_once(timeout_sec=0.05)
        request = InspectionCapture.Request()
        request.inspection_point = 'waypoint-2'
        request.source = 'patrol'
        request.archive = True
        future = client.call_async(request)
        while not future.done():
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=0.05)
        response = future.result()
        assert response.success, response.message
        result = json.loads(response.result_json)
        assert result['backend'] == 'passthrough'
        assert result['defects'] == []
        assert result['inspection_point'] == 'waypoint-2'
        assert result['source'] == 'patrol'
        assert Path(response.image_path).read_bytes() == jpeg
        assert response.annotated_path == ''
        assert (tmp_path / (response.capture_id + '.json')).is_file()
    finally:
        executor.shutdown()
        vision.destroy_node()
        client_node.destroy_node()
        rclpy.shutdown()
