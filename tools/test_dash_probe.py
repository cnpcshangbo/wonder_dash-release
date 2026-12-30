"""The probe must never drive a robot that has just reconnected."""
import io
import json
import os
from pathlib import Path
import sys
import threading
import time

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'wonder_dash_driver'),
                str(ROOT / 'wonder_dash_driver' / 'test')]

import dash_probe  # noqa: E402, I100
from test_ble import FakeBleak, wait  # noqa: E402
from wonder_dash_driver import protocol  # noqa: E402
from wonder_dash_driver.ble import BleLink  # noqa: E402

GO = protocol.encode_drive_packed(0, 60)     # turn left
STOP = protocol.STOP_PACKET


@pytest.fixture
def robot():
    """Provide a stand-in for bleak that turns left while it was last told to drive."""
    bleak, done = FakeBleak(), threading.Event()
    bleak.silent = bleak.stuck = bleak.held = False

    def send_sensor_data():
        ticks = 0
        while not done.wait(0.03):
            for client in bleak.clients[-1:]:
                turning = client.writes[-1:] not in ([], [STOP]) and not bleak.stuck
                ticks += 20 if turning else 0
                packet = bytearray(20)
                packet[14:16] = (-ticks).to_bytes(2, 'little', signed=True)
                packet[16:18] = ticks.to_bytes(2, 'little', signed=True)
                status = bytearray(20)
                status[11] = 0x24 if bleak.held else 0x30
                if protocol.DASH_SENSOR_UUID in client.notify and not bleak.silent:
                    client.notify[protocol.DASH_SENSOR_UUID](None, packet)
                    client.notify[protocol.DOT_SENSOR_UUID](None, status)

    sender = threading.Thread(target=send_sensor_data)
    sender.start()
    yield bleak
    done.set()
    sender.join()


@pytest.fixture
def make_link(robot):
    links = []

    def make():
        links.append(BleLink(bleak=robot))
        return links[-1]
    yield make
    for link in links:
        link.close()


def connect(link, ask=lambda question: ''):
    probe = dash_probe.Probe(link, io.StringIO(), ask)
    probe.connect()
    return probe


def test_a_drop_while_driving_ends_the_step_and_only_a_stop_follows(robot, make_link):
    probe = connect(make_link())
    threading.Timer(0.3, lambda: robot.clients[0].drop()).start()
    with pytest.raises(dash_probe.LinkDropped):
        probe.run('step', 3.0, GO)
    assert probe.stop_after_drop()
    time.sleep(0.4)
    assert GO in robot.clients[0].writes
    assert robot.clients[1].writes == [STOP]


def test_a_drop_during_a_long_question_ends_the_step(robot, make_link):
    probe = connect(make_link())
    robot.clients[0].drop()
    wait(lambda: len(robot.clients) == 2 and probe.link.connected)
    for _ in range(600):        # pushes the disconnect out of the event queue
        robot.clients[1].notify[protocol.DASH_SENSOR_UUID](None, bytearray(20))
    with pytest.raises(dash_probe.LinkDropped):
        probe.pulse('next', GO)
    assert GO not in robot.clients[1].writes


def test_the_log_tells_why_the_link_dropped_and_how_long_writes_took(robot, make_link):
    probe = connect(make_link())
    robot.write_time, robot.write_error = 0.2, OSError('no answer')
    with pytest.raises(dash_probe.LinkDropped):
        probe.run('step', 3.0, GO)
    log = [json.loads(line) for line in probe.log.getvalue().splitlines()]
    assert any('no answer' in entry.get('reason', '') for entry in log)
    assert any(entry['data'] == GO.hex() and entry['took'] >= 0.2
               for entry in log if entry.get('kind') == 'written')
    robot.write_time, robot.write_error = 0.002, None
    assert probe.stop_after_drop()


def test_a_pulse_reports_movement_and_delays(robot, make_link):
    result = connect(make_link()).pulse('turn', GO)
    assert result['moved'] and result['left_ticks'] < 0 < result['right_ticks']
    # 20 ticks every 0.03 s, minus what the thread loses by oversleeping
    assert 450 < result['right_ticks_per_s'] < 700
    assert result['start_delay_s'] < 0.2 and result['stop_delay_s'] < 0.2


def test_a_pulse_survives_silence_and_says_so(robot, make_link):
    probe = connect(make_link())
    timers = [threading.Timer(0.8, lambda: setattr(robot, 'silent', True)),
              threading.Timer(1.8, lambda: setattr(robot, 'silent', False))]
    for timer in timers:
        timer.start()
    result = probe.pulse('turn', GO)
    assert result['left_ticks_per_s'] is None and result['theta_per_s'] is None
    assert result['longest_gap_s'] > 0.8


def test_a_robot_that_does_not_move_is_reported(robot, make_link, capsys):
    robot.stuck = True
    result = connect(make_link()).pulse('turn', GO)
    assert result['moved'] is False and result['start_delay_s'] is None
    assert 'DID NOT MOVE' in capsys.readouterr().out


def test_what_queued_up_before_a_step_is_logged_but_not_counted(robot, make_link):
    probe = connect(make_link())
    time.sleep(0.5)
    start = time.monotonic()
    dash, dot = probe.run('step', 0.3)
    assert dash and dot and min(stamp for stamp, _ in dash + dot) >= start
    stamps = [json.loads(line)['t'] for line in probe.log.getvalue().splitlines()]
    assert min(stamps) < start - 0.3


def test_scales_uses_the_tape_readings(robot, make_link, monkeypatch):
    readings = iter(['100', '600', 'oops', '300', '300', *[''] * 3])
    probe = connect(make_link(), ask=lambda question: next(readings))
    pulse = {'left_ticks': 2500, 'right_ticks': 2500}
    monkeypatch.setattr(probe, 'pulse', lambda *_: dict(pulse))
    probe.scales()
    assert probe.findings['1 drive +100']['mm_per_tick'] == 0.2
    assert probe.findings['2 drive -100']['mm_per_tick'] is None
    assert probe.findings['4 drive -100']['tape_mm'] == ['300', '300']


def test_connection_step_counts_drops_and_never_drives(robot, make_link):
    plans = {'nothing': [(0.4, None)], 'stops': [(0.1, None), (0.6, STOP)]}
    probe = connect(make_link())

    def drop_every_second_connection():
        for i in (2, 4):            # the first one was made before the step began
            wait(lambda: len(robot.clients) > i and len(robot.clients[i].writes) > 1, 10.0)
            robot.clients[i].drop()

    dropper = threading.Thread(target=drop_every_second_connection)
    dropper.start()
    probe.connection(make_link, rounds=2, plans=plans)
    dropper.join()
    assert probe.findings['nothing']['dropped_after_s'] == []
    assert probe.findings['stops']['dropped_after_s'] == pytest.approx([0.1, 0.1], abs=0.1)
    assert [probe.findings[name]['connections'] for name in plans] == [2, 2]
    assert len(robot.clients) == 5
    assert {packet for client in robot.clients for packet in client.writes} == {STOP}


@pytest.mark.parametrize('held', [True, False])
def test_lifted_step_drives_only_when_the_robot_says_it_is_held(robot, make_link, held):
    robot.held = held
    probe = connect(make_link())
    if held:
        probe.lifted()
        assert probe.findings['lifted turn +120']['moved']
    else:
        with pytest.raises(SystemExit, match='not report being held'):
            probe.lifted()
        assert set(robot.clients[0].writes) == {STOP}


def test_drop_step_cuts_nothing_when_the_robot_does_not_turn(robot, make_link):
    robot.stuck = True
    cuts = []
    with pytest.raises(SystemExit, match='not turning'):
        connect(make_link()).drop(make_link, cut=cuts.append)
    assert cuts == []


def test_a_failed_reconnect_is_reported(robot, make_link):
    probe = connect(make_link())
    robot.visible = False
    robot.clients[0].drop()
    wait(lambda: not probe.link.connected)
    assert probe.stop_after_drop(timeout=0.3) is False


@pytest.mark.parametrize('observer', ['presses Enter', 'interrupts'])
def test_drop_step_measures_from_the_drop_without_reconnecting(robot, make_link, observer):
    connections, moments = [], []

    def cut(_address):
        moments.append(time.monotonic())
        robot.clients[0].drop()
        time.sleep(1.5)             # bluetoothctl is slow, and cuts what it finds then
        if len(robot.clients) > 1:
            robot.clients[1].drop()

    def watch(_limit):
        time.sleep(1.2)             # longer than an automatic reconnect takes
        connections.append(len(robot.clients))
        moments.append(time.monotonic())
        if observer == 'interrupts':
            raise KeyboardInterrupt
        return True

    probe = connect(make_link())
    probe.drop(make_link, cut=cut, watch=watch)
    finding = probe.findings['drop']
    assert connections == [1]
    if observer == 'presses Enter':
        assert finding['stopped_while_disconnected'] is True
        assert finding['stopped_after_s'] == pytest.approx(
            moments[1] - moments[0], abs=0.15)
    else:
        assert finding['stopped_while_disconnected'] is None
        assert finding['stopped_after_s'] is None
    assert finding['last_command_was_drive'] and not finding['moving_after_reconnect']
    assert len(robot.clients) == 2
    assert robot.clients[0].writes[-1] == GO
    assert set(robot.clients[1].writes) == {STOP}


@pytest.mark.parametrize('typed, expected', [(b'\n', True), (b'', None), (None, False)])
def test_wait_for_enter(monkeypatch, typed, expected):
    read, write = os.pipe()
    if typed is not None:
        os.write(write, typed)
        os.close(write)
    with os.fdopen(read) as keyboard:
        monkeypatch.setattr(sys, 'stdin', keyboard)
        assert dash_probe.wait_for_enter(0.1) is expected
    if typed is None:
        os.close(write)
