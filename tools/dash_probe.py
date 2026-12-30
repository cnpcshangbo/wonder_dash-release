#!/usr/bin/env python3
"""
Measure how a real Dash behaves. Needs Python 3.10+ and bleak, but not ROS.

Without --go it runs against the simulated robot, so it is safe to try first.
Every raw packet goes to a log file, so results can be re-analysed later. If the
connection drops, the step ends. The script then reconnects once, only to send a stop.

    python3 tools/dash_probe.py listen --go            # does not move
    python3 tools/dash_probe.py connection --go        # does not move, connects 24 times
    python3 tools/dash_probe.py directions --go        # on the floor, camera running
    python3 tools/dash_probe.py scales --go            # on the floor, with a tape measure
    python3 tools/dash_probe.py drop --go              # on the floor, turns on the spot
    python3 tools/dash_probe.py lifted --go            # held up, wheels free
"""
import argparse
from collections import Counter
from datetime import datetime
import json
from pathlib import Path
import select
import shutil
import statistics
import subprocess
import sys
import termios
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'wonder_dash_driver'))

from wonder_dash_driver import protocol  # noqa: E402
from wonder_dash_driver.kinematics import wrap_delta  # noqa: E402
from wonder_dash_driver.link import EventKind  # noqa: E402

STOP = protocol.STOP_PACKET
MOVED = 3       # ticks, about 0.6 mm: less than this is not motion

# What to send after connecting, as (seconds, packet). On 2026-12-25 four connections
# dropped 2.0 to 4.6 s after they began, each soon after its first drive command.
CONNECTION_PLANS = {
    'nothing': [(6.0, None)],
    'stops from 1.7 s': [(1.7, None), (4.3, STOP)],
    'stops from 5 s': [(5.0, None), (3.0, STOP)],
}


def bleak_dash_spin(speed):
    """Encode a turn exactly as bleak-dash does, to compare it with ours."""
    raw = speed if speed >= 0 else 0x8000 + abs(speed)
    return bytes((protocol.CMD_DRIVE, 0, raw & 0xFF, raw >> 8))


def lin_ang(linear, angular):
    """Encode the 0x25 command from SI units."""
    return protocol.encode_lin_ang(linear, angular, 0.5, 4.0)


def wait_for_enter(seconds):
    """Return True once Enter is pressed, False when time is up, None without a keyboard."""
    if sys.stdin.isatty():
        termios.tcflush(sys.stdin, termios.TCIFLUSH)     # forget earlier key presses
    if not select.select([sys.stdin], [], [], seconds)[0]:
        return False
    return True if sys.stdin.readline() else None


def cut_connection(address):
    """Make this computer's Bluetooth service drop the robot."""
    if not shutil.which('bluetoothctl'):
        raise SystemExit('bluetoothctl is missing, so this step cannot run.')
    subprocess.run(['bluetoothctl', 'disconnect', address], check=False, timeout=15,
                   stdout=subprocess.DEVNULL)


def slope(points):
    """Return the rate of change of (time, value) pairs, or None if there are too few."""
    if len(points) < 5:
        return None
    return round(statistics.linear_regression(*zip(*points)).slope, 3)


def travel(start, sample):
    """Return the left ticks, right ticks and heading gained since another sample."""
    return (wrap_delta(start.left_ticks, sample.left_ticks, 65536),
            wrap_delta(start.right_ticks, sample.right_ticks, 65536),
            wrap_delta(start.pose_theta, sample.pose_theta, 65.536))


class LinkDropped(SystemExit):
    """The connection was lost during a step."""

    def __init__(self, label, stamp):
        super().__init__(f'The connection dropped during "{label}". Start this step again.')
        self.stamp = stamp


class Probe:
    """One recorded session with a robot."""

    def __init__(self, link, log, ask):
        self.link, self.log, self.ask = link, log, ask
        self.findings = {}
        self.last_dash = None
        self.slowest_write = 0.0
        self._session = 0

    def record(self, **fields):
        self.log.write(json.dumps(fields) + '\n')

    def receive(self):
        """Collect and record what has arrived."""
        events = self.link.poll(time.monotonic())
        for event in events:
            fields = {'t': event.stamp, 'kind': event.kind.value}
            if event.kind is EventKind.DISCONNECTED:
                fields['reason'] = event.data.decode(errors='replace')
            else:
                fields['data'] = event.data.hex()
            if event.kind is EventKind.WRITTEN:
                fields['took'] = round(event.took, 4)
                self.slowest_write = max(self.slowest_write, event.took)
            self.record(**fields)
        return events

    def connect(self, timeout=60.0):
        self.link.start()
        end, shown = time.monotonic() + timeout, None
        while not self.link.connected:
            if self.link.detail != shown:
                shown = self.link.detail
                print('  ', shown)
            if time.monotonic() > end:
                raise SystemExit('Could not connect. Is the official app still connected? '
                                 'If the robot is moving, switch it off.')
            time.sleep(0.1)
        self._session = self.link.sessions
        print('  ', self.link.detail)

    def stop_after_drop(self, timeout=30.0):
        """Wait until the link has reconnected, which stops the robot."""
        print('THE CONNECTION DROPPED. Pick the robot up if it moves.\n'
              'Reconnecting to stop it.')
        end = time.monotonic() + timeout
        while self.link.sessions == self._session or not self.link.connected:
            if time.monotonic() > end:
                print('COULD NOT RECONNECT. The robot was not told to stop: '
                      'switch it off if it moves.')
                return False
            time.sleep(0.05)
        self.receive()
        print('Reconnected and stopped.')
        return True

    def run(self, label, seconds, packet=None):
        """
        Hold one drive packet for a while. Returns the decoded samples.

        Raises LinkDropped when the connection is lost, or was lost since the
        last step. The link reconnects by itself, so nothing may drive after that.
        """
        dash, dot = [], []
        self.receive()      # what queued up during a question is not part of this step
        start = refreshed = time.monotonic()
        # Events alone are not enough: during a long question the queue overflows.
        if self.link.sessions != self._session or not self.link.connected:
            raise LinkDropped(label, start)
        self.record(t=start, step=label, command=packet.hex() if packet else None,
                    clock=datetime.now().isoformat(timespec='milliseconds'))
        if packet:
            self.link.set_velocity(packet)
        while (now := time.monotonic()) < start + seconds:
            if packet and now - refreshed > 0.1:
                self.link.set_velocity(packet)
                refreshed = now
            for event in self.receive():
                if event.kind is EventKind.DISCONNECTED:
                    raise LinkDropped(label, event.stamp)
                if event.kind is EventKind.DASH:
                    dash.append((event.stamp, protocol.decode_dash(event.data)))
                    self.last_dash = dash[-1]
                elif event.kind is EventKind.DOT:
                    dot.append((event.stamp, protocol.decode_dot(event.data)))
            time.sleep(0.01)
        return dash, dot

    def pulse(self, label, packet, seconds=1.2):
        """Move briefly, stop, and measure the total, the delays and the steady speed."""
        self.slowest_write = 0.0
        before, _ = self.run(label + ' before', 0.4)
        go = time.monotonic()
        moving, _ = self.run(label, seconds, packet)
        halt = time.monotonic()
        after, _ = self.run(label + ' stop', 1.0, STOP)
        if not before or not after:
            raise SystemExit('No wheel data arrived. Run "listen" and check the log.')
        path = [(stamp, travel(before[-1][1], s))
                for stamp, s in (before[-1:] + moving + after)]
        end = path[-1][1]
        started = [t for t, now in path if max(abs(now[0]), abs(now[1])) >= MOVED]
        rolling = [t for t, now in path
                   if max(abs(end[0] - now[0]), abs(end[1] - now[1])) >= MOVED]
        # The robot speeds up for more than a second, so only the last third counts.
        steady = [(t, now) for t, now in path if go + seconds * 2 / 3 < t <= halt]
        result = {
            'moved': bool(started),
            'left_ticks': int(end[0]), 'right_ticks': int(end[1]), 'theta': round(end[2], 3),
            'left_ticks_per_s': slope([(t, now[0]) for t, now in steady]),
            'right_ticks_per_s': slope([(t, now[1]) for t, now in steady]),
            'theta_per_s': slope([(t, now[2]) for t, now in steady]),
            'start_delay_s': round(started[0] - go, 2) if started else None,
            'stop_delay_s': round(max(0.0, rolling[-1] - halt), 2) if rolling else None,
            'longest_gap_s': round(max(b[0] - a[0] for a, b in zip(path, path[1:])), 2),
            'slowest_write_s': round(self.slowest_write, 3)}
        if not started:
            print(f'   {label}: THE ROBOT DID NOT MOVE')
        return result

    # --- steps ---

    def listen(self):
        """Packet rate, gaps, noise at rest and status flags. No motion."""
        print('Leave the robot standing still for 20 seconds.')
        dash, dot = self.run('listen', 20.0)
        for name, samples in (('dash', dash), ('dot', dot)):
            gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
            self.findings[name] = {
                'packets': len(samples),
                'rate_hz': round(len(gaps) / sum(gaps), 1) if gaps else 0,
                'longest_gap_s': round(max(gaps), 3) if gaps else None,
                'lost_by_sequence': sum(
                    (b[1].seq - a[1].seq - 1) % 16 for a, b in zip(samples, samples[1:]))}
        if dot:
            last = dot[-1][1]
            self.findings['at_rest'] = {
                'picked_up': last.picked_up,
                'status_bytes': Counter(f'0x{s.flags:02x}' for _, s in dot),
                'accel': [round(statistics.mean(s.accel[i] for _, s in dot), 2)
                          for i in range(3)]}
        if dash:
            self.findings['drift_at_rest'] = {
                'theta': round(dash[-1][1].pose_theta - dash[0][1].pose_theta, 4),
                'gyro_z_mean': round(statistics.mean(s.gyro[2] for _, s in dash), 4),
                'left_ticks': dash[-1][1].left_ticks - dash[0][1].left_ticks,
                'right_ticks': dash[-1][1].right_ticks - dash[0][1].right_ticks}

    def connection(self, make_link, rounds=8, plans=None):
        """When a new connection drops. Sends nothing but stops, so the robot stays still."""
        plans = plans or CONNECTION_PLANS
        print(f'The robot does not move. Connecting {rounds * len(plans)} times.')
        for name in plans:
            self.findings[name] = {'connections': 0, 'dropped_after_s': [], 'slowest_write_s': 0.0}
        for i in range(rounds):
            for name, parts in plans.items():
                self.link.close()
                self.link = make_link()
                self.connect()
                self.link.reconnect = False     # one connection per attempt
                begin, self.slowest_write = time.monotonic(), 0.0
                finding = self.findings[name]
                finding['connections'] += 1
                try:
                    for seconds, packet in parts:
                        self.run(f'connection {i + 1}: {name}', seconds, packet)
                except LinkDropped as drop:
                    finding['dropped_after_s'].append(round(drop.stamp - begin, 2))
                    print('   dropped')
                    time.sleep(1.0)     # a stuck write may fail later than the link
                self.receive()      # also the write that failed, if one did
                finding['slowest_write_s'] = round(
                    max(finding['slowest_write_s'], self.slowest_write), 3)

    def directions(self):
        """Which way each command moves the robot. A camera or a person watches."""
        self.ask('Put the robot on the floor with 0.5 m free all round, and start the '
                 'camera. It moves nine times without asking again. Ready?')
        for label, packet in {
            'packed turn +120': protocol.encode_drive_packed(0, 120),
            'packed turn -120': protocol.encode_drive_packed(0, -120),
            'packed drive +120': protocol.encode_drive_packed(120, 0),
            'packed drive -120': protocol.encode_drive_packed(-120, 0),
            'lin_ang turn +0.5 rad/s': lin_ang(0.0, 0.5),
            'lin_ang turn -0.5 rad/s': lin_ang(0.0, -0.5),
            'lin_ang drive +0.15 m/s': lin_ang(0.15, 0.0),
            'bleak-dash turn +120': bleak_dash_spin(120),
            'bleak-dash turn -120': bleak_dash_spin(-120),
        }.items():
            print('  ', label)
            self.findings[label] = self.pulse(label, packet)

    def scales(self):
        """Metres per tick, speed per count, and the robot's own heading."""
        reading = self.ask(
            'Put the robot on the floor with 1 m free in front. Lay a tape measure along its '
            'path, fixed to the floor. Reading at its front edge now, in mm?')
        for i, counts in enumerate((100, -100, 100, -100), 1):
            label = f'{i} drive {counts:+d}'
            result = self.findings[label] = self.pulse(
                label, protocol.encode_drive_packed(counts, 0), 3.0)
            before, reading = reading, self.ask(f'{label}: reading now, in mm?')
            result['tape_mm'] = [before, reading]
            try:
                ticks = abs(result['left_ticks'] + result['right_ticks']) / 2
                result['mm_per_tick'] = round(abs(float(reading) - float(before)) / ticks, 5)
            except (ValueError, ZeroDivisionError):
                result['mm_per_tick'] = None        # not a number, or no motion
        self.ask('The tape is no longer needed. The robot makes eight more moves by itself. '
                 'Ready?')
        for i, (linear, angular) in enumerate(
                ((50, 0), (-50, 0), (20, 0), (-20, 0), (0, 100), (0, -100), (0, 40), (0, -40)), 5):
            label = f'{i} ' + (f'drive {linear:+d}' if linear else f'turn {angular:+d}')
            self.findings[label] = self.pulse(
                label, protocol.encode_drive_packed(linear, angular), 3.0)
        self.ask('Mark on the floor which way the robot faces. It will turn left about three '
                 'times. Count the turns. Ready?')
        result = self.findings['long turn'] = self.pulse(
            'long turn', protocol.encode_drive_packed(0, 100), 24.0)
        result['seen_degrees'] = self.ask(
            'How far did it turn altogether, in degrees? One whole turn is 360.')

    def lifted(self):
        """Whether the robot itself refuses to drive while it is held."""
        self.ask('Hold the robot still and upright, with its wheels off the floor. Ready?')
        _, dot = self.run('lifted: check', 0.5)
        if not dot or not dot[-1][1].picked_up:
            raise SystemExit('The robot does not report being held, so nothing was driven. '
                             'Lift it higher and repeat.')
        for label, packet in {'lifted turn +120': protocol.encode_drive_packed(0, 120),
                              'lifted drive +120': protocol.encode_drive_packed(120, 0)}.items():
            self.findings[label] = self.pulse(label, packet)
        self.findings['seen'] = self.ask('Did the wheels turn, once, twice or never?')

    def drop(self, make_link, cut=cut_connection, watch=wait_for_enter, limit=20.0):
        """
        Watch the robot while the connection is down. Drives once, before the drop.

        Reconnecting would stop the robot and look as if it had stopped by itself,
        so it is ruled out before the connection is cut.
        """
        self.ask('Put the robot on the floor with 0.5 m free all round. It turns on the spot, '
                 'and after 3 seconds the connection is cut. Press Enter again the moment it '
                 'stops turning. Ready?')
        finding = self.findings['drop'] = {'disconnected': False}
        packet = protocol.encode_drive_packed(0, 60)

        def turned(first, second):
            """Return how far each wheel rolled, in ticks, while turning left."""
            left, right, _ = travel(first, second)
            return (right - left) / 2

        moving, _ = self.run('drop: driving', 3.0, packet)
        half = moving[len(moving) // 2:]
        if len(half) < 5 or turned(half[0][1], half[-1][1]) < 10 * MOVED:
            raise SystemExit('The robot is not turning, so the connection was not cut.')
        self.link.reconnect = False
        self.record(t=time.monotonic(), step='drop: cutting')
        cutter = threading.Thread(target=cut, args=(self.link.device_address,), daemon=True)
        cutter.start()
        try:
            # Keep driving, so that the last command before the drop is not a stop.
            self.run('drop: waiting for the drop', 20.0, packet)
        except LinkDropped as drop:
            dropped = drop.stamp
        else:
            raise SystemExit('The connection did not drop, so this step shows nothing.')

        print(f'DISCONNECTED. Press Enter when the robot stops. Waiting {limit:.0f} s at most.')
        try:
            pressed = watch(limit)
        except KeyboardInterrupt:
            pressed = None          # still reconnect below: the robot may be turning
        now, last = time.monotonic(), self.last_dash
        finding.update(
            disconnected=True,
            dropped_at=time.strftime('%H:%M:%S', time.localtime(time.time() - now + dropped)),
            last_command_was_drive=self.link.last_written == packet,
            stopped_while_disconnected=pressed,
            stopped_after_s=round(now - dropped, 1) if pressed else None)
        self.record(t=now, step='drop: observed', dropped=dropped, pressed=pressed,
                    last_written=self.link.last_written.hex())
        if pressed is None:
            print('No observation was made.')
        if not finding['last_command_was_drive']:
            print('A stop went out before the drop, so this run says nothing. Repeat it.')

        print('Reconnecting. The first command is a stop, and nothing drives after it.')
        self.receive()
        self.link.close()
        cutter.join(20.0)       # or it could cut the new connection as well
        self.link = make_link()
        self.connect()
        finding['seconds_until_reconnected'] = round(time.monotonic() - dropped, 1)
        self.run('drop: settle', 1.0, STOP)
        after, _ = self.run('drop: check', 2.0, STOP)
        if not after:
            raise SystemExit('No wheel data after reconnecting. Pick the robot up.')

        speed = turned(half[0][1], half[-1][1]) / (half[-1][0] - half[0][0])
        ticks = turned(last[1], after[0][1])
        finding.update({
            'moving_after_reconnect': abs(turned(after[0][1], after[-1][1])) >= MOVED,
            # From the last packet before the drop until 1 s after reconnecting, so
            # braking is included. Only meaningful if the robot kept its counters.
            'ticks_while_disconnected': int(ticks),
            'seconds_turning_by_ticks': round(ticks / speed, 1),
            'seen': self.ask('Is the robot still now? Anything else you noticed?')})


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('step', choices=[
        'listen', 'connection', 'directions', 'scales', 'drop', 'lifted'])
    parser.add_argument('--go', action='store_true', help='use a real robot')
    parser.add_argument('--address', default='', help='Bluetooth address, if there are several')
    parser.add_argument('--out', type=Path, default=Path('probe_logs'))
    args = parser.parse_args()

    if args.go and args.step not in ('listen', 'connection') and not sys.stdin.isatty():
        parser.error('this step asks questions, so it needs a terminal; over SSH use ssh -t')

    options = {}
    if args.go:
        from wonder_dash_driver.ble import BleLink

        def make_link():
            return BleLink(args.address)
    else:
        from wonder_dash_driver.fake import FakeDash
        robot = FakeDash()

        def make_link():
            return robot

        def watch(_limit):
            time.sleep(2.0)
            robot.poll()        # the simulated robot keeps turning
            return False        # and nobody presses Enter

        robot.lifted = args.step == 'lifted'
        options = {'cut': lambda _address: robot.drop(), 'watch': watch}
        print('SIMULATED robot. Add --go to use a real one.')

    def ask(question):
        if not args.go:
            print(question, '(simulated, skipped)')
            return 'simulated'
        return input(question + ' ')

    args.out.mkdir(parents=True, exist_ok=True)
    kind = 'real' if args.go else 'simulated'
    name = f'{time.strftime("%Y%m%d-%H%M%S")}-{args.step}-{kind}'
    with open(args.out / f'{name}.jsonl', 'w') as log:
        probe = Probe(make_link(), log, ask)
        try:
            probe.connect()
            if args.step == 'drop':
                probe.drop(make_link, **options)
            elif args.step == 'connection':
                probe.connection(make_link, rounds=8 if args.go else 1)
            else:
                getattr(probe, args.step)()
        except LinkDropped as drop:
            probe.findings['aborted'] = str(drop)
            probe.findings['stopped_after_reconnecting'] = probe.stop_after_drop()
            raise
        finally:
            probe.link.close()        # sends stop
            (args.out / f'{name}.summary.json').write_text(
                json.dumps({'robot': kind, **probe.findings}, indent=2) + '\n')
    print(json.dumps(probe.findings, indent=2))
    print(f'Saved {args.out / name}.jsonl and .summary.json')


if __name__ == '__main__':
    main()
