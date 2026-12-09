"""BlueZ D-Bus GATT adapter isolated behind a guardable import.
受可受控导入隔离的 BlueZ D-Bus GATT 适配层。

``dbus_next`` is optional at import time: when it or BlueZ is absent,
``available()`` returns ``False`` and the daemon exits gracefully instead of
crashing. The rest of the package stays standard-library only.
``dbus_next`` 在导入期是可选的：缺失或其无 BlueZ 时 ``available()`` 返回
``False``，守护进程优雅退出而非崩溃；包内其余模块仍仅依赖标准库。
"""

from __future__ import annotations

import asyncio
import logging
import os
import socket
import threading

from iir_common.robot_preferences import load_prefs

from .protocol import (
    CHAR_PROV_RESULT_UUID,
    CHAR_STATUS_UUID,
    CHAR_WIFI_CONFIG_UUID,
    CHAR_WIFI_SCAN_UUID,
    SERVICE_UUID,
    ChunkAssembler,
    FragmentError,
    InvalidJson,
    PayloadTooLarge,
    advertise_name,
    encode_result,
    encode_scan,
    encode_status,
    parse_config,
)
from .settings import Settings
from .state import Provisioner
from .status import build_status, read_battery, read_ipv4
from .wifi import run_nmcli, scan_wifi

_LOGGER = logging.getLogger(__name__)

try:
    from dbus_next import Variant
    from dbus_next.aio import MessageBus
    from dbus_next.service import (
        PropertyAccess,
        ServiceInterface,
        dbus_property,
        method,
    )

    _DBUS_AVAILABLE = True
except ImportError:  # pragma: no cover - exercised only without dbus-next
    _DBUS_AVAILABLE = False

APP_PATH = '/com/xzcit/iir/ble'
SERVICE_PATH = f'{APP_PATH}/service0'
ADV_PATH = f'{APP_PATH}/advertisement0'

_CHAR_PATHS = {
    CHAR_STATUS_UUID: f'{SERVICE_PATH}/char0',
    CHAR_WIFI_SCAN_UUID: f'{SERVICE_PATH}/char1',
    CHAR_WIFI_CONFIG_UUID: f'{SERVICE_PATH}/char2',
    CHAR_PROV_RESULT_UUID: f'{SERVICE_PATH}/char3',
}


def available() -> bool:
    """Return whether ``dbus-next`` and a system D-Bus socket are present.
    返回 ``dbus-next`` 与系统 D-Bus socket 是否可用。
    """
    if not _DBUS_AVAILABLE:
        return False
    if os.environ.get('DBUS_SYSTEM_BUS_ADDRESS'):
        return True
    return os.path.exists('/run/dbus/system_bus_socket')


if _DBUS_AVAILABLE:

    class _ObjectManager(ServiceInterface):
        """Expose the GATT application object tree to BlueZ.
        向 BlueZ 暴露 GATT 应用对象树。
        """

        def __init__(self, objects: dict):
            super().__init__('org.freedesktop.DBus.ObjectManager')
            self._objects = objects

        @method()
        def GetManagedObjects(self) -> 'a{oa{sa{sv}}}':
            return self._objects

    class _Service(ServiceInterface):
        """BlueZ ``GattService1`` interface.
        BlueZ ``GattService1`` 接口。
        """

        def __init__(self, uuid: str):
            super().__init__('org.bluez.GattService1')
            self._uuid = uuid

        @dbus_property(access=PropertyAccess.READ)
        def UUID(self) -> 's':
            return self._uuid

        @dbus_property(access=PropertyAccess.READ)
        def Primary(self) -> 'b':
            return True

    class _Characteristic(ServiceInterface):
        """BlueZ ``GattCharacteristic1`` with async read/write handlers.
        BlueZ ``GattCharacteristic1``，读写处理器为异步执行。
        """

        def __init__(self, uuid: str, flags: list[str], on_read=None, on_write=None):
            super().__init__('org.bluez.GattCharacteristic1')
            self._uuid = uuid
            self._flags = flags
            self._on_read = on_read
            self._on_write = on_write
            self._value = b''

        @dbus_property(access=PropertyAccess.READ)
        def UUID(self) -> 's':
            return self._uuid

        @dbus_property(access=PropertyAccess.READ)
        def Service(self) -> 'o':
            return SERVICE_PATH

        @dbus_property(access=PropertyAccess.READ)
        def Flags(self) -> 'as':
            return self._flags

        @dbus_property(access=PropertyAccess.READ)
        def Value(self) -> 'ay':
            return list(self._value)

        @method()
        async def ReadValue(self, options: 'a{sv}') -> 'ay':
            if self._on_read is not None:
                self._value = await asyncio.to_thread(self._on_read)
            return list(self._value)

        @method()
        async def WriteValue(self, value: 'ay', options: 'a{sv}'):
            if self._on_write is not None:
                result = await asyncio.to_thread(self._on_write, bytes(value))
                if isinstance(result, (bytes, bytearray)):
                    # Emit Notify so a write-triggered scan reaches subscribers.
                    # 发出 Notify，使写入触发的扫描结果送达订阅者。
                    self.set_value(result)
            return None

        def set_value(self, payload: bytes) -> None:
            self._value = bytes(payload)
            self.emit_properties_changed({'Value': Variant('ay', list(self._value))})

    class _Advertisement(ServiceInterface):
        """BlueZ ``LEAdvertisement1`` interface.
        BlueZ ``LEAdvertisement1`` 接口。
        """

        def __init__(self, local_name: str):
            super().__init__('org.bluez.LEAdvertisement1')
            self._local_name = local_name

        @dbus_property(access=PropertyAccess.READ)
        def Type(self) -> 's':
            return 'peripheral'

        @dbus_property(access=PropertyAccess.READ)
        def LocalName(self) -> 's':
            return self._local_name

        @dbus_property(access=PropertyAccess.READ)
        def ServiceUUIDs(self) -> 'as':
            return [SERVICE_UUID]

        @method()
        def Release(self):
            return None


class GattServer:
    """Register the GATT application and advertise it through BlueZ.
    通过 BlueZ 注册 GATT 应用并广播。
    """

    def __init__(self, settings: Settings, provisioner: Provisioner, verify_token):
        self._settings = settings
        self._provisioner = provisioner
        self._verify_token = verify_token
        self._assembler = ChunkAssembler(settings.max_payload)
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._bus = None
        self._ready = threading.Event()
        self._started = False
        self._error: Exception | None = None
        self._chars: dict = {}

    def start(self) -> None:
        """Start the D-Bus event loop and register the application.
        启动 D-Bus 事件循环并注册应用。
        """
        if not available():
            raise RuntimeError('dbus or bluez unavailable')
        self._ready.clear()
        self._error = None
        self._thread = threading.Thread(target=self._thread_main, name='ble-gatt', daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout=15):
            self._error = TimeoutError('ble gatt start timeout')
        if self._error is not None:
            raise RuntimeError('ble gatt start failed') from self._error

    def stop(self) -> None:
        """Stop the event loop and unregister the application.
        停止事件循环并注销应用。
        """
        loop = self._loop
        if loop is None:
            return

        def _shutdown() -> None:
            try:
                if self._bus is not None:
                    self._bus.disconnect()
            except Exception:  # noqa: BLE001 - shutdown must stay best effort
                _LOGGER.warning('dbus disconnect failed')
            finally:
                loop.stop()

        loop.call_soon_threadsafe(_shutdown)
        if self._thread is not None:
            self._thread.join(timeout=5)
        self._loop = None
        self._started = False

    def notify(self, char_uuid: str, payload: bytes) -> None:
        """Emit a notification thread-safely from any caller thread.
        从任意调用线程安全地发送通知。
        """
        loop = self._loop
        if loop is None or not self._started:
            return

        def _emit() -> None:
            characteristic = self._chars.get(char_uuid)
            if characteristic is not None:
                characteristic.set_value(payload)

        loop.call_soon_threadsafe(_emit)

    def _thread_main(self) -> None:
        loop = asyncio.new_event_loop()
        self._loop = loop
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._start_async())
        # Startup errors are surfaced through ``start()`` instead of the thread.
        # 启动错误通过 ``start()`` 上报，而非线程。
        except Exception as exc:  # noqa: BLE001
            self._error = exc
            self._loop = None
            self._ready.set()
            loop.close()
            return
        self._started = True
        self._ready.set()
        try:
            loop.run_forever()
        finally:
            self._started = False
            loop.close()

    async def _start_async(self) -> None:
        self._bus = await MessageBus().connect()

        self._chars = {
            CHAR_STATUS_UUID: _Characteristic(
                CHAR_STATUS_UUID,
                ['read', 'notify'],
                on_read=self._read_status,
            ),
            CHAR_WIFI_SCAN_UUID: _Characteristic(
                CHAR_WIFI_SCAN_UUID,
                ['read', 'write', 'write-without-response', 'notify'],
                on_read=self._read_scan,
                on_write=self._read_scan,
            ),
            CHAR_WIFI_CONFIG_UUID: _Characteristic(
                CHAR_WIFI_CONFIG_UUID,
                ['write', 'write-without-response'],
                on_write=self._write_config,
            ),
            CHAR_PROV_RESULT_UUID: _Characteristic(
                CHAR_PROV_RESULT_UUID,
                ['read', 'notify'],
                on_read=self._read_result,
            ),
        }

        objects = {
            SERVICE_PATH: {
                'org.bluez.GattService1': {
                    'UUID': Variant('s', SERVICE_UUID),
                    'Primary': Variant('b', True),
                },
            },
        }
        for char_uuid, characteristic in self._chars.items():
            objects[_CHAR_PATHS[char_uuid]] = {
                'org.bluez.GattCharacteristic1': {
                    'UUID': Variant('s', char_uuid),
                    'Service': Variant('o', SERVICE_PATH),
                    'Flags': Variant('as', characteristic._flags),
                    'Value': Variant('ay', []),
                },
            }

        hostname = socket.gethostname()
        advertisement = _Advertisement(
            advertise_name(hostname, self._settings.name_prefix, 24),
        )

        self._bus.export(APP_PATH, _ObjectManager(objects))
        self._bus.export(SERVICE_PATH, _Service(SERVICE_UUID))
        for char_uuid, characteristic in self._chars.items():
            self._bus.export(_CHAR_PATHS[char_uuid], characteristic)
        self._bus.export(ADV_PATH, advertisement)

        adapter_path = f'/org/bluez/{self._settings.adapter}'
        introspection = await self._bus.introspect('org.bluez', adapter_path)
        proxy = self._bus.get_proxy_object('org.bluez', adapter_path, introspection)
        gatt_manager = proxy.get_interface('org.bluez.GattManager1')
        await gatt_manager.call_register_application(APP_PATH, {})
        advertising_manager = proxy.get_interface('org.bluez.LEAdvertisingManager1')
        await advertising_manager.call_register_advertisement(ADV_PATH, {})
        _LOGGER.info('BLE GATT application registered on %s', self._settings.adapter)

    def _current_ssid(self) -> str | None:
        try:
            result = run_nmcli(['-t', '-f', 'ACTIVE,SSID', 'dev', 'wifi', 'list'], timeout=5.0)
        except Exception:  # noqa: BLE001 - status must stay best effort
            return None
        if result.returncode != 0:
            return None
        for line in str(result.stdout or '').splitlines():
            active, separator, ssid = line.partition(':')
            if not separator or active.strip().lower() != 'yes':
                continue
            ssid = ssid.replace('\\:', ':').replace('\\\\', '\\').strip()
            if ssid:
                return ssid
        return None

    def _read_status(self) -> bytes:
        prefs = load_prefs(str(self._settings.prefs_path))
        status = build_status(
            socket.gethostname(),
            self._current_ssid(),
            read_ipv4(),
            prefs,
            read_battery(),
            self._settings.fw_version,
        )
        return encode_status(status)

    def _read_scan(self) -> bytes:
        return encode_scan(scan_wifi())

    def _read_result(self) -> bytes:
        return encode_result(self._provisioner.snapshot())

    def _notify_error(self, code: str) -> None:
        result = self._provisioner.snapshot()
        result['error'] = code
        self.notify(CHAR_PROV_RESULT_UUID, encode_result(result))

    def _fail(self, code: str) -> None:
        """Drive the state machine to ``failed`` and notify the result.
        将状态机置为 ``failed`` 并通知结果。
        """
        self._provisioner.mark_failed(code)
        self.notify(CHAR_PROV_RESULT_UUID, encode_result(self._provisioner.snapshot()))

    def _write_config(self, value: bytes) -> None:
        try:
            payload = self._assembler.feed(value)
        except PayloadTooLarge:
            self._fail('payload_too_large')
            return
        except FragmentError:
            self._fail('invalid_json')
            return
        if payload is None:
            return
        try:
            cfg = parse_config(payload)
        except InvalidJson:
            self._fail('invalid_json')
            return

        token = cfg.get('token')
        if not isinstance(token, str) or not self._verify_token(token):
            # Fail closed: unauthorized writes never reach nmcli.
            # 失败关闭：未授权写入绝不触发 nmcli。
            self._notify_error('unauthorized')
            return

        ok, error = self._provisioner.submit(cfg)
        if not ok:
            result = self._provisioner.snapshot()
            result['error'] = error
            self.notify(CHAR_PROV_RESULT_UUID, encode_result(result))
