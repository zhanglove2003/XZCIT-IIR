"""Unit tests for inference backend selection and mock behaviour.
推理后端选择与 mock 行为的单元测试。
"""

import numpy as np

from iir_vision_rknn.backends import DEFAULT_LABELS, MockBackend, build_backend, load_labels


def test_default_labels_use_person():
    """Default fallback labels focus on YOLO person detection.
    默认回退标签统一为 YOLO 人员识别（person）。
    """
    assert DEFAULT_LABELS == ('person',)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    detections = MockBackend().infer(image)
    assert len(detections) == 2
    assert all(d.label == 'person' for d in detections)


def test_mock_backend_scales_detections_to_frame():
    """Scale deterministic mock boxes to the supplied frame size.
    将确定性 mock 检测框按给定画面尺寸缩放。
    """
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    detections = MockBackend(['person']).infer(image)
    assert len(detections) == 2
    assert detections[0].label == 'person'
    assert 0.0 < detections[0].x_min < detections[0].x_max < 640.0
    assert 0.0 < detections[0].y_min < detections[0].y_max < 480.0


def test_load_labels_skips_comments_and_blank_lines(tmp_path):
    """Parse both single-column COCO labels and bilingual label rows while ignoring comments.
    解析单列 COCO 标签与双语标签行并忽略注释。
    """
    path = tmp_path / 'labels.txt'
    path.write_text(
        '# comment\n\nperson\ncar,车辆\n',
        encoding='utf-8')
    labels, display = load_labels(str(path))
    assert labels == ['person', 'car']
    assert display['person'] == '人员'
    assert display['car'] == '车辆'


def test_auto_backend_without_model_falls_back_to_mock():
    """Use the mock backend when no RKNN model is configured.
    未配置 RKNN 模型时使用 mock 后端。
    """
    backend = build_backend(kind='auto', model_file='', labels=['person'])
    assert backend.name == 'mock'


def test_passthrough_backend_does_not_load_a_model():
    """Create a capture-only backend without loading the configured model.
    创建纯抓拍后端时不加载配置的模型。
    """
    backend = build_backend(kind='passthrough', model_file='/missing/model.rknn')
    assert backend.name == 'passthrough'
    backend.release()


def test_unknown_backend_kind_is_rejected():
    """Reject unsupported backend names instead of guessing.
    拒绝不支持的 backend 名称而不是自行猜测。
    """
    try:
        build_backend(kind='magic', model_file='', labels=['person'])
    except ValueError as exc:
        assert 'magic' in str(exc)
    else:
        raise AssertionError('expected ValueError')
