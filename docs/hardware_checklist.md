# Hardware checklist

Finds out whether the driver's assumptions hold on a real Dash. Part A needs no ROS.

## Before you start

- Charge the robot. Close the official app and any other program connected to it. Dash
  accepts one connection.
- Clear the floor, away from stairs and table edges. Keep one hand free to pick it up.
- Nobody else should be using the robot.
- Rehearse each command without `--go` first. That uses a simulated robot.

Run from the folder that contains `tools/`, with a Python that has bleak. That may be a
virtual environment: replace `python3` below with its `bin/python`. The steps ask
questions, so over SSH use `ssh -t`. Logs go to `probe_logs/`; keep both files of every
run, they are the evidence. Each step in the log carries the time of day, to find it in a
video.

If the connection drops, whether the robot is moving or a question is waiting, the step
ends. The script reconnects once, only to send a stop, and says whether that worked. Until
then the robot may keep moving, so pick it up. Then start the step over. The log says why
the connection ended (`reason`) and how long each command took to send (`took`).

Use the script rather than a program of your own: a program that ignores a dropped
connection drives again as soon as it is back.

## Part A: protocol, with `tools/dash_probe.py`

| # | Command | Robot | What it decides | Status |
|---|---|---|---|---|
| A1 | `python3 tools/dash_probe.py listen --go` | Standing still | Sensor rate, lost packets | Done 2026-12-25 |
| A1b | `python3 tools/dash_probe.py connection --go` | Standing still; it doesn't move | Why new connections drop | To do, before anything that moves |
| A2 | `python3 tools/dash_probe.py directions --go` | On the floor, 0.5 m clear, camera running | Which way each command moves it | Done 2026-12-25, except `lin_ang drive` |
| A3 | `python3 tools/dash_probe.py scales --go` | On the floor, 1 m clear, tape measure | Tick size, heading, slow speeds | Speeds done 2026-12-25 by the robot's own sensors; tick size once by camera; tape or calipers to do |
| A4 | `python3 tools/dash_probe.py drop --go` | On the floor, 0.5 m clear, camera running | Whether it stops when Bluetooth drops | To do. On 2026-12-25 a program was killed instead, with no log |
| A5 | `python3 tools/dash_probe.py lifted --go` | Held up, wheels free | Whether it refuses to drive while held | To do |

Stop if one fails. The results so far are in
[protocol.md](https://github.com/cnpcshangbo/wonder_dash/blob/main/wonder_dash_driver/doc/protocol.md)
under "Checked on a robot".

For every move the script reports `moved`, `start_delay_s`, `stop_delay_s`,
`longest_gap_s` and `slowest_write_s`. Send the log and stop testing if

- `moved` is false in A2 or A3,
- `slowest_write_s` or `longest_gap_s` is over 0.5, or
- the connection drops, except in A1b.

A1 passes when both packet types arrive, few are lost, `picked_up` is false, and
`accel` is about (0, 0, 9.8). `status_bytes` may show both `0x30` and `0x20`.

A1b connects 24 times, takes about four minutes and sends nothing but stops. Nobody has
to watch, but the robot must be on. On 2026-12-25 five of ten connections dropped, all 2.0
to 2.6 seconds after they began, one of them with nothing but stops.

Every connection, `nothing` included, starts with one stop before the sensors are switched
on. Times count from when the sensors are on, as in the figures for 2026-12-25, give or take
0.1 s. Compare `dropped_after_s`:

| Drops with | Then |
|---|---|
| `nothing` too | Repeated commands are not the cause. Time is, or the one stop that is sent while connecting. Let the driver wait after connecting |
| both `stops` | Sending a command matters. Look at `slowest_write_s`; try writes without response |
| only `stops from 1.7 s` | A command early in a connection matters. Let the driver wait |
| none | It was the radio or the robot that day. Repeat it on another day before trusting it |

For A2, compare the signs in the summary with the video:

| If | Then set |
|---|---|
| `packed turn +120` turns right, seen from above | `angular_sign: -1` |
| Turning left gives a negative `theta` | Stop. The heading decoder is wrong |
| Driving forward gives negative `left_ticks` or `right_ticks` | That side's tick sign to `-1` |
| `packed` does nothing but `lin_ang` works | `drive_encoding: lin_ang` |

A3 needs a person with a tape measure for the first five of its eight questions.

1. Fix the tape to the floor along the robot's path. Always read it at the front edge.
2. The robot drives forward and back twice, 3 seconds and about 0.5 m each. After each
   move, type the new reading in mm.
3. It makes eight more moves by itself. Take the tape away first.
4. Mark which way it faces. It turns left for 24 seconds, about three times round. Type
   the total in degrees; a video helps.

Calipers can replace the tape for the tick size. Measure the drive wheel's diameter with
its tread and the distance between the middles of both treads. At 1200 ticks per turn:

| Tick | Wheel diameter | Distance between the wheels |
|---|---|---|
| 0.192 mm, by camera, the driver's default | 73.3 mm | 94 mm |
| 0.197 mm, by the robot | 75.2 mm | 96 mm |
| 0.2055 mm, by the manufacturer's constants | 78.5 mm | 100 mm |

With the tape:

- Metres per tick: the mean of `mm_per_tick` over the four measured moves, divided by 1000.
  The driver assumes 0.000192, the robot's own position says 0.000197. Set
  `wheel_diameter` = metres per tick × 1200 / π.
- Floorboards in a video can replace the tape, but measure ten or more boards together:
  these two values differ by only 3%.
- `packed_linear_lsb` = ticks per second × metres per tick / counts.
- Heading: `seen_degrees` against `theta` of the long turn. If they agree,
  `packed_angular_lsb` = `theta_per_s` / counts.
- `track_width` = (`right_ticks` − `left_ticks`) × metres per tick / `theta`, from the
  long turn.
- If the robot doesn't move at 20 counts, or 40 when turning, raise `min_speed` in
  `core.py`.

**A4 matters for safety.** The robot turns on the spot. After 3 seconds the script cuts the
connection itself with `bluetoothctl disconnect`, and doesn't reconnect while you watch.
Press Enter the moment the robot stops. After 20 seconds, or after Enter, it reconnects,
sends a stop, waits 1 second and then checks for 2 seconds that the encoders stand still.
If the robot isn't turning, nothing is cut.

- `last_command_was_drive` must be true. Otherwise a stop went out before the drop and the
  run says nothing.
- `stopped_while_disconnected` is what you saw: true, false after 20 seconds, or null if
  nobody was watching. `stopped_after_s` counts from the drop.
- `seconds_turning_by_ticks` estimates the same time from the encoders. It includes braking
  after the reconnect, so it reads slightly high. The robot kept its counters through the
  drops on 2026-12-25.
- `moving_after_reconnect` covers those 2 seconds and must be false.
- If the robot keeps turning while disconnected, say so in [safety.md](safety.md) as a fact,
  with the time. If it stops, write down how fast; the warning about crashes stays either way.
- This is an orderly disconnect. Walking out of range may behave differently.

In A5 the script first checks that the robot reports being held; otherwise it drives
nothing. If `moved` is false although `slowest_write_s` is small, the robot itself refuses
to drive while held. The driver refuses anyway (`stop_when_lifted`).

## Part B: the driver, needs ROS near the robot

Put the values from part A in a copy of `dash.yaml` and start with
`params_file:=<your file> address:=<the robot's address>`. Record everything with
`ros2 bag record -a`. Keep the robot on the floor unless a test says otherwise: the driver
refuses to move while it is lifted.

B1 to B3 were done on 2026-12-28 with the present driver. The status of all others is of
2026-12-25, with an older version. For the numbers see
[Driver tests on a real robot](results-driver.md).

While you record, give `ros2 topic pub` the option `-w 2`. Then it waits until both the recorder
and the driver are listening. Without it the first second or two of a command can get lost, and the
robot drives too short a way:

```bash
ros2 topic pub -w 2 -r 10 --times 30 /dash/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

| # | Test | Passes when | Status |
|---|---|---|---|
| B1 | `ros2 topic hz /dash/odom` for 60 s | Steady rate, no gap over 0.5 s | Passed 2026-12-28 |
| B2 | Publish `cmd_vel` 0.1 m/s, then stop publishing | Stands still within 1 s: 0.5 s of waiting, then braking | Passed 2026-12-28 |
| B3 | `angular.z` 0.5, then -0.5 | Turns left, then right | Passed 2026-12-28 |
| B4 | `drive_distance` 0.5, five times | Mean error under 5%, by tape measure | Repeat: once, without a tape |
| B5 | `turn` 1.5708 and -1.5708, five times each | Mean error under 5° | Repeat: the driver reported the angle too early |
| B6 | Four sides of a 0.5 m square, back to the start | Write down position and heading error by tape measure, and what `odom` claimed | Repeat: real error not measured |
| B7 | `e_stop` while driving | Stops; ignores `cmd_vel` until released | Passed |
| B8 | Lift it while publishing `cmd_vel` without a break, put it down. Keep fingers off the wheels | Wheels stop within 1 s and stay still until `cmd_vel` pauses; `picked_up` in `/diagnostics` | Repeat: by eye the wheels ran for about 5 s. The bag shows whether the robot reported it late or didn't obey the stop |
| B9 | With `stop_when_lifted: false`, hold it up, publish a slow `cmd_vel` without a break, turn Bluetooth off and on | Reconnects, stays still until `cmd_vel` pauses for `pause_time`, `odom` doesn't jump | Passed standing still, cut with `bluetoothctl disconnect`. With wheels turning: to do |
| B10 | Ctrl-C while driving slowly, camera running | Stops | Repeat: nobody saw for certain when it stopped |
| B11 | White and dark objects at 5, 10, 20, 30 cm from each sensor, by tape measure | Write down reflectance and range | Repeat, see below. Rear: to do |
| B12 | Button, light and sound, one of each | They work | Light and sound passed. Button: to do |
| B13 | Turn on the spot, then `pkill -9 -f dash_driver` | The driver starts again by itself and stops the robot. Write down how long that takes. It stays still although `cmd_vel` goes on | To do |
| B14 | Start the driver ten times and drive for 10 s each | Any drop comes within `settle_time`, before the robot moves | To do |

The limits in B4 and B5 are proposals, not requirements.

### Calibrating turns

Do not scale the turns by the missing 1.5°. The driver of 2026-12-25 sent its stop up to 2°
early and reported the angle at that moment. The robot then turned on: 3 to 5° in the logs
of part A, from 0.5 to 1.0 rad/s. The simulated robot shows the same: reported 1 to 2°
short, really up to 3° too far. The driver now reports the angle once the robot stands
still. Record `/dash/odom` in every run.

1. Is the robot's own heading right? Mark which way it faces. Send `turn` 31.416 (five
   rounds) at 0.5 rad/s, then -31.416. Compare the marks with `angle_turned`. If they
   differ by more than 1% (18°), the heading itself needs a scale.
2. Does it stop in the right place? Turn 30°, 90° and 180°, three times each way, and
   compare `angle_turned` with the goal. The same error at every angle: change
   `coast_time` by error ÷ 0.5 rad/s, up if it goes too far. An error that grows with the
   angle: go back to 1.
3. Repeat B6 and measure the real gap to the start with the tape. The reported turns
   explain only 0.04 m of the 0.176 m, so look at the heading in `odom` after each turn and
   along each side.

### Calibrating the infrared sensors

One run on 2026-12-25, backing away from an obstacle of unknown colour. The distances are
steps by the driver's own odometry, so the real ones may be 7% shorter. The raw values are
worked out from the published distances:

| Distance | Front left and right say | Raw value (255 is the most) |
|---|---|---|
| Touching | 0.062, 0.062 m | 243 or more |
| 5 cm | 0.067, 0.064 m | about 178, 212 |
| 20 cm | 0.254, 0.254 m | 13, 13 |
| 30 cm | nothing | under 10 |

So the sensors still tell distances apart at 5 cm; it is the borrowed formula that
doesn't. Raw value ≈ 4500 to 5300 ÷ (distance in cm)² fits both points, but two points on one
surface are not enough to change the driver. To get a curve:

1. Stand a sheet of white paper upright against something heavy. Put the robot's front
   against it, squarely.
2. Start `ros2 bag record /dash/odom /dash/range/front_left /dash/range/front_right
   /dash/range/rear`, then send `drive_distance` -0.35 at 0.05 m/s. Three times.
3. The same with matte black paper and with a wooden surface.
4. Turn the robot round and drive +0.35, for the rear sensor.
5. Fit raw value against distance for each sensor and surface. Take white paper as the
   default, publish the limits that were really reached, and write down how far off black
   is.

Also measure for the URDF: which side of 170 × 182 mm is the length, wheel diameter,
track width, caster and sensor positions.
