"""Exercise ROS shim callbacks with the fixtures used by Web-Next."""

import base64
import json
import threading
import zlib
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CompressedImage, LaserScan
from tf2_ros import Buffer

import ros_bridge_shim
from ros_bridge_shim import BridgeShim


def load_fixture(filename):
    return json.loads((Path(__file__).parent / 'fixtures' / filename).read_text(encoding='utf-8'))


def test_map_callback_emits_the_shared_wire_contract():
    fixture = load_fixture('map-frame.json')
    expected = fixture['frame']
    message = OccupancyGrid()
    message.info.width = expected['w']
    message.info.height = expected['h']
    message.info.resolution = expected['res']
    message.info.origin.position.x = expected['ox']
    message.info.origin.position.y = expected['oy']
    message.data = fixture['cells']
    frames = []
    shim = SimpleNamespace(_map_seq=expected['seq'] - 1, _reloc_lock=threading.Lock(),
                           emit=frames.append)

    BridgeShim.on_map(shim, message)

    assert len(frames) == 1
    frame = frames[0]
    assert {key: value for key, value in frame.items() if key != 'd'} == {
        key: value for key, value in expected.items() if key != 'd'
    }
    raw = zlib.decompress(base64.b64decode(frame['d'], validate=True))
    assert raw == zlib.decompress(base64.b64decode(expected['d'], validate=True))
    assert raw == bytes(cell % 256 for cell in fixture['cells'])
    assert shim._map_grid == {
        'data': raw, **{key: expected[key] for key in ('seq', 'w', 'h', 'res', 'ox', 'oy')},
    }
    assert BridgeShim.cached_map_frame(shim) == frame


def test_scan_callback_emits_and_caches_the_shared_wire_contract(monkeypatch):
    fixture = load_fixture('scan-frame.json')
    message = LaserScan()
    for field, value in fixture['laser_scan'].items():
        setattr(message, field, [float(point) for point in value] if field == 'ranges' else value)
    frames = []
    shim = SimpleNamespace(_scan_last_emit=0.0, _reloc_lock=threading.Lock(),
                           emit=frames.append)
    now = 10.0
    monkeypatch.setattr(ros_bridge_shim, 'time', SimpleNamespace(time=lambda: now))

    BridgeShim.on_scan(shim, message)
    expected = fixture['frame']
    assert json.loads(json.dumps(frames, allow_nan=False)) == [expected]
    assert shim._scan_pts == expected['p']
    assert shim._scan_pts_t == now

    now = 10.01
    BridgeShim.on_scan(shim, message)
    assert len(frames) == 1
    assert shim._scan_pts_t == 10.0

    now = 10.06
    message.ranges[-1] = 2.0
    BridgeShim.on_scan(shim, message)
    assert len(frames) == 2
    assert frames[1]['n'] == expected['n'] + 1
    assert frames[1]['p'][-1] == [71.62, 2.0]
    assert shim._scan_pts == frames[1]['p']
    assert shim._scan_pts_t == now


def test_image_callback_emits_the_shared_wire_contract(monkeypatch):
    frames = []
    shim = SimpleNamespace(_img_last_emit=0.0,
                           emit=lambda frame, direct: frames.append((frame, direct)))
    now = 10.0
    monkeypatch.setattr(ros_bridge_shim, 'time', SimpleNamespace(time=lambda: now))
    monkeypatch.setattr(ros_bridge_shim, 'WEB_IMG_QUALITY', 0)
    monkeypatch.setattr(ros_bridge_shim, 'WEB_IMG_INTERVAL_S', 0.066)

    samples = load_fixture('image-frames.json')
    for expected in samples:
        data = base64.b64decode(expected['d'], validate=True)
        message = CompressedImage(data=data)
        BridgeShim.on_image(shim, message)
        assert frames[-1] == (expected, False)
        before = len(frames)
        BridgeShim.on_image(shim, message)
        assert len(frames) == before
        now += 1.0

    assert len(frames) == 3

    png, jpeg, _ = samples
    original = base64.b64decode(jpeg['d'])
    encoded = base64.b64decode(png['d'])
    monkeypatch.setattr(ros_bridge_shim, '_reencode_jpeg', lambda data, quality: encoded)
    monkeypatch.setattr(ros_bridge_shim, 'IMG_PASSTHROUGH_BYTES', len(encoded))
    BridgeShim.on_image(shim, CompressedImage(data=original))
    assert frames[-1] == (png, False)

    now += 1.0
    monkeypatch.setattr(ros_bridge_shim, 'IMG_PASSTHROUGH_BYTES', len(encoded) - 1)
    BridgeShim.on_image(shim, CompressedImage(data=original))
    assert frames[-1] == (png, True)


def test_pose_callback_only_emits_when_tf_supplies_a_transform():
    fixture = load_fixture('pose-frame.json')
    expected = fixture['transform']
    transform = TransformStamped()
    transform.header.frame_id = expected['parent']
    transform.child_frame_id = expected['child']
    for field, value in expected['translation'].items():
        setattr(transform.transform.translation, field, value)
    for field, value in expected['rotation'].items():
        setattr(transform.transform.rotation, field, value)

    frames = []
    shim = SimpleNamespace(_tf_buffer=None, emit=frames.append)
    BridgeShim._pose_tick(shim)
    assert frames == []

    shim._tf_buffer = Buffer()
    BridgeShim._pose_tick(shim)
    assert frames == []
    shim._tf_buffer.set_transform_static(transform, 'wire-contract-test')
    BridgeShim._pose_tick(shim)
    assert frames == [fixture['frame']]

    shim._tf_buffer = Buffer()
    BridgeShim._pose_tick(shim)
    assert frames == [fixture['frame']]
