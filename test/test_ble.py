"""BleLink against a stand-in for bleak. No Bluetooth hardware is touched."""
import asyncio
import importlib
import time
from types import SimpleNamespace

import pytest
from wonder_dash_driver import protocol
from wonder_dash_driver.ble import BleLink
from wonder_dash_driver.link import EventKind

STOP = protocol.STOP_PACKET
GO = protocol.encode_drive_packed(100, 0)


class FakeBleak:
    """Implements the few bleak calls that BleLink makes."""

    def __init__(self, visible=True):
        self.visible = visible
        self.clients = []
        self.scans = 0
        self.connect_error = None
        self.write_error = None
        self.write_time = 0.002
        outer = self

        class Scanner:

            @staticmethod
            async def find_device_by_filter(filterfunc, timeout):
                outer.scans += 1
                await asyncio.sleep(0.01)
                device = SimpleNamespace(address='AA:BB:CC:DD:EE:FF', name='Dash')
                other = SimpleNamespace(address='11:22:33:44:55:66', name='Toaster')
                adv = SimpleNamespace(service_uuids=[protocol.SERVICE_UUID.upper()],
                                      local_name=None)
                blank = SimpleNamespace(service_uuids=[], local_name=None)
                assert not filterfunc(other, blank)
                return device if outer.visible and filterfunc(device, adv) else None

        class Client:

            def __init__(self, device, disconnected_callback):
                self.device = device
                self.on_lost = disconnected_callback
                self.writes = []
                self.notify = {}
                self.exited = False

            async def __aenter__(self):
                if outer.connect_error:
                    raise outer.connect_error
                self.loop = asyncio.get_running_loop()
                outer.clients.append(self)
                return self

            async def __aexit__(self, *_):
                self.exited = True
                self.on_lost(self)      # bleak reports our own disconnects too

            async def start_notify(self, uuid, callback):
                self.notify[uuid] = callback

            async def write_gatt_char(self, uuid, data):
                assert uuid == protocol.COMMAND_UUID
                await asyncio.sleep(outer.write_time)
                if outer.write_error:
                    raise outer.write_error
                self.writes.append(bytes(data))

            def drop(self):
                self.loop.call_soon_threadsafe(self.on_lost, self)

        self.BleakScanner = Scanner
        self.BleakClient = Client


def news(link):
    """Return the pending events, without the write reports."""
    return [e for e in link.poll() if e.kind is not EventKind.WRITTEN]


def wait(condition, timeout=3.0):
    end = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < end, 'timed out waiting'
        time.sleep(0.005)


@pytest.fixture
def make_link():
    links = []

    def make(bleak, **kwargs):
        link = BleLink(bleak=bleak, **kwargs)
        links.append(link)
        link.start()
        return link
    yield make
    for link in links:
        link.close()
        assert not link._thread.is_alive()


def test_connect_stops_first_and_delivers_notifications(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    client = bleak.clients[0]
    assert client.writes == [STOP]
    client.notify[protocol.DASH_SENSOR_UUID](None, bytearray(20))
    client.notify[protocol.DOT_SENSOR_UUID](None, bytearray(b'x' * 20))
    events = news(link)
    assert [e.kind for e in events] == [EventKind.CONNECTED, EventKind.DASH, EventKind.DOT]
    assert events[2].data == b'x' * 20
    assert link.poll() == []


def test_only_the_latest_velocity_is_sent_and_other_commands_all_are(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    lights = [protocol.encode_light('tail', i / 10, 0, 0) for i in range(10)]
    for i in range(200):
        link.set_velocity(protocol.encode_drive_packed(i, 0))
    for packet in lights:
        link.send(packet)
    link.set_velocity(STOP)
    client = bleak.clients[0]
    wait(lambda: lights[-1] in client.writes)
    assert [w for w in client.writes if w[0] == protocol.CMD_TAIL] == lights
    drives = [w for w in client.writes if w[0] == protocol.CMD_DRIVE]
    assert len(drives) < 20 and drives[-1] == STOP


def test_deadman_stops_a_robot_when_the_driver_hangs(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    link.set_velocity(GO)
    wait(lambda: GO in bleak.clients[0].writes)
    wait(lambda: bleak.clients[0].writes[-1] == STOP, timeout=2 * BleLink.DEADMAN)


def test_reconnects_without_replaying_old_commands(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    link.set_velocity(GO)
    wait(lambda: GO in bleak.clients[0].writes)
    bleak.clients[0].drop()
    wait(lambda: not link.connected)
    link.set_velocity(GO)
    link.send(b'\x1a')
    wait(lambda: len(bleak.clients) == 2 and link.connected)
    time.sleep(0.1)
    assert bleak.clients[1].writes == [STOP]
    events = news(link)
    assert [e.kind for e in events] == [
        EventKind.CONNECTED, EventKind.DISCONNECTED, EventKind.CONNECTED]
    assert events[1].data == b'connection lost'


def test_a_driver_that_hung_for_long_still_hears_of_the_reconnect(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    link.poll()
    bleak.clients[0].drop()
    wait(lambda: link.sessions == 2 and link.connected)
    for number in range(2000):
        bleak.clients[1].notify[protocol.DASH_SENSOR_UUID](None, number.to_bytes(2, 'big'))
    events = news(link)
    assert [e.kind for e in events[:2]] == [EventKind.DISCONNECTED, EventKind.CONNECTED]
    assert events[-1].data == (1999).to_bytes(2, 'big') and len(events) < 600
    assert link.poll() == []


def test_commands_still_waiting_when_the_link_drops_are_discarded(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    for _ in range(BleLink.MAX_PENDING):
        link.send(b'\x1a')
    link.set_velocity(GO)
    bleak.clients[0].drop()
    wait(lambda: len(bleak.clients) == 2 and link.connected)
    assert bleak.clients[0].writes.count(b'\x1a') < BleLink.MAX_PENDING
    time.sleep(0.1)
    assert bleak.clients[1].writes == [STOP]


def test_stays_down_after_a_drop_when_told_to(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    link.reconnect = False
    link.set_velocity(GO)
    wait(lambda: link.last_written == GO)
    bleak.clients[0].drop()
    wait(lambda: not link._thread.is_alive())
    assert len(bleak.clients) == 1 and bleak.clients[0].writes[-1] == GO
    assert [e.kind for e in news(link)] == [EventKind.CONNECTED, EventKind.DISCONNECTED]


@pytest.mark.parametrize('error', [None, OSError('no answer')])
def test_reports_how_long_each_write_took(make_link, error):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    link.poll()
    bleak.write_time, bleak.write_error = 0.3, error
    link.set_velocity(GO)
    time.sleep(0.4)
    event = next(e for e in link.poll() if e.kind is EventKind.WRITTEN)
    assert event.data == GO and event.took == pytest.approx(0.3, abs=0.05)
    bleak.write_time, bleak.write_error = 0.002, None


def test_a_failed_write_leads_to_a_reconnect(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    bleak.write_error = OSError('radio gone')
    link.send(b'\x1a')
    reasons = []

    def lost():
        reasons.extend(e.data for e in news(link) if e.kind is EventKind.DISCONNECTED)
        return reasons
    wait(lost)
    assert reasons[0] == b'write failed: OSError: radio gone'
    wait(lambda: 'radio gone' in link.detail)     # it keeps trying, and keeps failing
    bleak.write_error = None
    wait(lambda: link.connected)


def test_keeps_trying_when_no_robot_or_connect_fails(make_link):
    bleak = FakeBleak(visible=False)
    link = make_link(bleak, max_backoff=0.5)
    wait(lambda: bleak.scans >= 2)
    assert not link.connected and link.poll() == []
    bleak.connect_error = RuntimeError('le-connection-abort-by-local')
    bleak.visible = True
    wait(lambda: 'le-connection-abort' in link.detail)
    bleak.connect_error = None
    wait(lambda: link.connected)


def test_close_stops_the_robot_and_disconnects(make_link):
    bleak = FakeBleak()
    link = make_link(bleak)
    wait(lambda: link.connected)
    link.set_velocity(GO)
    wait(lambda: GO in bleak.clients[0].writes)
    link.close()
    assert bleak.clients[0].writes[-1] == STOP and bleak.clients[0].exited
    assert not link.connected and news(link)[-1].data == b'closed by the driver'


def test_address_selects_one_robot(make_link):
    bleak = FakeBleak()
    link = make_link(bleak, address='00:00:00:00:00:01', max_backoff=0.5)
    wait(lambda: bleak.scans >= 2)
    assert not bleak.clients
    link.close()
    link = make_link(bleak, address='aa:bb:cc:dd:ee:ff')
    wait(lambda: link.connected)


def held_by_system(bleak, *addresses):
    """Let the stand-in report robots that this computer is still connected to."""
    class Adapter:

        @staticmethod
        async def get():
            return Adapter

        @staticmethod
        async def get_connected_devices(uuids):
            assert uuids == [protocol.SERVICE_UUID]
            return [SimpleNamespace(address=a, name='Dash') for a in addresses]
    bleak.BleakAdapter = Adapter


def test_takes_over_the_connection_of_a_crashed_driver(make_link):
    bleak = FakeBleak(visible=False)            # a connected robot does not advertise
    held_by_system(bleak, '11:22:33:44:55:66', 'AA:BB:CC:DD:EE:FF')
    link = make_link(bleak, address='aa:bb:cc:dd:ee:ff')
    wait(lambda: link.connected)
    assert bleak.scans == 0 and link.device_address == 'AA:BB:CC:DD:EE:FF'
    assert bleak.clients[0].writes == [STOP]


def test_does_not_take_a_connected_robot_without_being_told(make_link):
    bleak = FakeBleak(visible=False)
    held_by_system(bleak, 'AA:BB:CC:DD:EE:FF')
    link = make_link(bleak, max_backoff=0.5)
    wait(lambda: 'AA:BB:CC:DD:EE:FF is still connected' in link.detail)
    assert not bleak.clients
    bleak.visible = True                        # another robot, free to connect to
    wait(lambda: link.connected)


def test_finds_open_connections_with_the_bleak_of_ubuntu_24_04(make_link, monkeypatch):
    manager = importlib.import_module('bleak.backends.bluezdbus.manager')

    def device(address, connected, uuid):
        return {'org.bluez.Device1': {
            'Address': address, 'Alias': 'Dash', 'Connected': connected, 'UUIDs': [uuid]}}

    async def bluez():
        return SimpleNamespace(_properties={
            '/org/bluez/hci0': {'org.bluez.Adapter1': {}},
            '/a': device('AA:BB:CC:DD:EE:FF', False, protocol.SERVICE_UUID),
            '/b': device('AA:BB:CC:DD:EE:FF', True, 'toaster'),
            '/c': device('AA:BB:CC:DD:EE:FF', True, protocol.SERVICE_UUID)})
    monkeypatch.setattr(manager, 'get_global_bluez_manager', bluez)
    bleak = FakeBleak(visible=False)
    bleak.__name__ = 'bleak'
    link = make_link(bleak, address='AA:BB:CC:DD:EE:FF')
    wait(lambda: link.connected)
    assert bleak.scans == 0 and bleak.clients[0].device.details['path'] == '/c'
