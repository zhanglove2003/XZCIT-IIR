"""Exercise ROS shim callbacks with the fixtures used by Web-Next."""

import base64
import json
import threading
import zlib
from pathlib import Path
from types import SimpleNamespace

from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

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
