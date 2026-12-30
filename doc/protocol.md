# Dash Bluetooth protocol

Not documented by the manufacturer. This page says what the driver assumes, where that
comes from, and what is still open. Parts of it were checked on one Dash on 2026-12-25;
"Checked on a robot" below lists them. **Everything else is taken from other projects.**

Sources: [M] morseapi, [B] bleak-dash, [W] axlan/WonderPy (constants and layouts taken
from the manufacturer's library by the author of that fork), [P] pydashbot (tuned on a
real robot), [R] brentrager/dash. Links are in NOTICE.

## Bluetooth

| | UUID (`af23xxxx-879d-6186-1f49-deca0e85d9c1`) |
|---|---|
| Service, advertised by Dash and Dot | `7777` |
| Commands: one id byte, then the payload | `0002` |
| Notifications: accelerometer, buttons, flags (Dash and Dot) | `0003` |
| Notifications: gyro, wheels, proximity (Dash only) | `0006` |

Notifications are 20 bytes. Users can rename their robot, so the driver looks for the
service as well as the name.

## Commands used

| Id | Payload | Meaning |
|---|---|---|
| `02` | see below | Drive. All zero stops |
| `25` | see below | Drive with acceleration limits |
| `03`, `0b`, `0c` | r, g, b | Neck, left ear, right ear |
| `04`, `08` | brightness | Tail, eye |
| `18` | 14-byte name, 4 more bytes | Play a sound |
| `1a` | none | Stop the sound |

Known but not used: `09` with a 16-bit mask, high byte first, selects which of the 12 eye LEDs
are lit.

### Drive, `02` (`drive_encoding: packed`)

Two signed 11-bit numbers, linear and angular, two's complement:

    byte 1  linear, low 8 bits
    byte 2  angular, low 8 bits
    byte 3  bits 0-2 linear high bits, bits 3-5 angular high bits

[M], [R] and two more projects agree on this layout, and it works on a real robot in both
directions. [B] instead sends `0x8000 + |speed|` for negative values, which turns the
robot left as well.

### Drive, `25` (`drive_encoding: lin_ang`)

The same first three bytes, then linear and angular acceleration, 10 bits each: low bytes
in bytes 4 and 5, high bits in byte 6 (bits 0-1 linear, bits 2-3 angular). Units from [W]:
2 mm/s, 8 mrad/s, 1 cm/s², 64 mrad/s².

## Sensor packets

`s12` is a signed 12-bit number, `s16` signed 16-bit, low byte first.

Accelerometer packet (`0003`):

| Bytes | Field |
|---|---|
| 0 | Sequence number in the high 4 bits |
| 2, 3, 6 with high bits in 4 and 5 | Acceleration x, y, z, `s12`, ±2 g |
| 7 | Microphone level |
| 8 | Buttons: `10` main, `20`, `40`, `80` |
| 11 | Flags: `01` bump or clap, `02` sound playing, `04` picked up, `08` bump or stall, `10` and `20` see below |

Gyro packet (`0006`):

| Bytes | Field |
|---|---|
| 0 | Sequence number, and high bits of the yaw rate |
| 5, 3, 2 with high bits in 4 and 0 | Rotation rate x, y, z, `s12`, ±500°/s |
| 6, 7, 8 | Reflected infrared: right, left, rear. Larger is closer |
| 10, 11 with high bits in 9 | Robot's own position x, y in mm, `s12`. Wraps at ±2.048 m |
| 12-13 | Robot's own heading in mrad, `s16` |
| 14-15, 16-17 | Left and right encoder, `s16`, 1200 per wheel turn |
| 18, 19 | Head tilt and pan, 0.01 rad |

## Checked on a robot

One Dash, 2026-12-25, seventeen moves of 1.2 or 2 s. This isn't a calibration: all
figures come from the robot's own sensors unless a camera is named. A camera confirmed the
directions.

| What | Result |
|---|---|
| Sensor rate | 25.0 per second for both packets. None lost in 20 s standing still |
| Positive angular value | Turns left, counter-clockwise. The robot's heading grows |
| Driving forward | Both encoders count up |
| `02`, turning | 7.4 to 8.0 mrad/s per count at 60 and 120 counts, like `25`. Steady about 0.7 s after the command |
| `25` with 0.5 rad/s | 0.44 to 0.51 rad/s once steady |
| `02`, driving | 9.6 to 10.1 ticks/s per count at 50, 100 and 200 counts, both ways, with no offset. At 0.192 mm per tick that is 1.8 to 1.9 mm/s per count. Steady only after about 1 s at 100 counts and 1.2 s at 200, so shorter pulses read low |
| Delay from command to motion | About 0.1 s for driving, but 0.6 s in the one run at 50 counts; 0.4 to 0.5 s for turning with `02`, 0.5 to 0.6 s with `25` |
| Delay from stop to standstill | Up to 0.32 s. Until then it goes on for 3 to 5° when turning at 0.5 to 1.0 rad/s, and 8 to 36 mm when driving at 0.1 to 0.4 m/s |
| Infrared, front | Raw 243 or more when touching, 178 and 212 at 5 cm, 13 at 20 cm, under 10 at 30 cm. One obstacle of unknown colour, one run, distances by odometry and not by tape |
| Encoder tick | 0.197 mm by the robot's own position, the same at every speed. So it probably computes its position from the ticks, and this confirms nothing about real distance |
| Encoder tick, by camera | 0.192 mm, give or take 0.005: 327 mm for 1698 ticks, one run, by a checkerboard on the floor and the height of the wheel hub. A single measurement, and the driver's default. The manufacturer's constants give 0.2055 mm. A caliper on the wheel should settle it: at 1200 ticks per turn, 0.192 mm means a wheel of 73.3 mm, 0.197 mm one of 75.2 mm, and 0.2055 mm one of 78.5 mm |
| Track width | 94 mm if a tick is 0.192 mm (the default), 96 mm if it is 0.197 mm |
| Accelerometer at rest | z = 10.27 m/s², 5% more than gravity. Not corrected |
| Flags `10` and `20` | Both set at rest, both clear from 0.1 s after a drive command until 0.4 to 0.8 s after the stop. At rest `10` also drops out now and then (13% of packets in one run). So `20` alone doesn't mean "on its side", as [M] and [B] have it |
| Flag `04` | Set in all 76 packets while held, clear in all others |

New connections drop. Of ten connections that lasted over 2 s, five dropped. The last
sensor packet came 2.0 to 2.6 s after connecting every time. The five that got past that
point ran for another 3 to 29 s, until the program ended. Driving isn't the cause: one of
the five had received nothing but stops. The first command isn't a good explanation
either: in four cases commands had begun 0.4 to 0.8 s before, in the fifth right after
connecting. In the four with a drive command the robot never reacted to it, although
sensor data kept coming for up to 0.8 s, so a stop would probably not have arrived either.
The `connection` step of `tools/dash_probe.py` looks for the cause. Until it is known, the
driver sends only stops for the first 3 s (`settle_time`). It reports the slowest write in
`/diagnostics`.

The ROS driver ran on the robot the same day. docs/results-driver.md in the repository
has the results.

Without commands it probably drives on. A script drove at 100 counts for 3 s and was
then killed without a stop. The video shows the robot leaving the picture about 3.1 s after
it began to move, so hardly anything after the last command is on it. It had to be fetched.
There's no log. The Bluetooth connection was probably still open, because BlueZ keeps it
when a program dies. So this was a test of silence, not of a lost connection.

## Open questions

| Question | Evidence | Setting |
|---|---|---|
| How long is one encoder tick? | 0.2055 mm from the wheel size in [W], 0.1985 mm in [P], 0.197 and 0.192 mm above | `wheel_diameter`, `ticks_per_rev` |
| Are the speeds right against a tape measure, and below 50 counts? | Not tried | `packed_linear_lsb`, `packed_angular_lsb` |
| Does the robot stop when Bluetooth drops, or when commands stop? | Probably not when commands stop, see above. Not tried with a lost connection | none |
| Does the robot itself refuse to drive while held? | Unknown. The one attempt lost its connection after 0.4 s | `stop_when_lifted` works either way |
| Why do new connections drop? | See above | none |

docs/hardware_checklist.md in the repository has a procedure for each of these.
