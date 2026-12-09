"""Exercise the ROS shim's map callback with the fixture used by Web-Next."""

import base64
import json
import threading
import zlib
from pathlib import Path
from types import SimpleNamespace

from nav_msgs.msg import OccupancyGrid

from ros_bridge_shim import BridgeShim


def test_map_callback_emits_the_shared_wire_contract():
    fixture = json.loads(
        (Path(__file__).parent / 'fixtures/map-frame.json').read_text(encoding='utf-8'),
    )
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
