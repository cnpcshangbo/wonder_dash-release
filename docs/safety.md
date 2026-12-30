---
title: Safety
---

# Safety

## When the robot stops by itself

- `cmd_vel` has been silent for 0.5 s (`cmd_timeout`).
- The robot reports being picked up (`stop_when_lifted`).
- The emergency stop is on.
- The driver exits, or hangs for 0.6 s.
- An action moves the wrong way, stalls, times out or loses wheel data.

After a reconnect the driver sends a stop first and never replays old commands. A program that
keeps publishing `cmd_vel` doesn't restart the robot after an interruption:

- After a reconnect, being picked up or the emergency stop, `cmd_vel` has to pause for 2 s
  (`pause_time`) or send zero before the robot follows it again. Commands also stop arriving for
  a moment when a computer is busy, so a shorter gap isn't a pause. If the driver itself hangs,
  that counts as 0.1 s at most.
- After a crash of the driver, `cmd_vel` has to send zero. A pause isn't enough, because the new
  driver may not hear a running program for a while.

Until then `/diagnostics` says what the driver is waiting for. If your program never sends zero:
`ros2 topic pub --once /dash/cmd_vel geometry_msgs/msg/Twist`.

This only protects while one program publishes `cmd_vel`. If a second one sends zero, the first is
followed again. Where a pause is enough, the same happens if the network or the program itself was
stuck for more than 2 s and then carries on. Actions aren't held back: a program that repeats its
goal after an interruption moves the robot. A new driver only knows that it follows a crash if our
launch file started it. If you start one by hand, first end every program that publishes
`cmd_vel`.

## When the robot does not stop by itself

**If the driver crashes or Bluetooth drops while the robot moves, expect it to keep
moving.** All the stops above are sent by the driver over Bluetooth, so none of them works
then. On 2026-12-25 we killed a test program while Dash drove at about 0.2 m/s. Dash drove
out of the camera's view and had to be fetched. How far it would have gone wasn't
measured, nor what it does when Bluetooth itself drops.

What the driver does about it:

- Bluetooth drops: it warns in the log, reconnects and sends a stop first. That took 1 to
  3.9 s in our tests, or 0.2 to 0.8 m at 0.2 m/s. It can't work out of range.
- The driver crashes: the launch file starts it again after 1 s, and it sends a stop as
  soon as it is connected. This needs `address`. Linux keeps the old connection open, so
  the robot can't be found by searching. Without `address`, run
  `bluetoothctl disconnect <address>` or pick the robot up. The emergency stop is off
  after a restart.
- New connections drop: five of our first ten did and three of five on 2026-12-28, all within
  2.0 to 2.6 s of connecting, cause unknown. So the driver sends only stops for the first 3 s. On
  2026-12-28 it connected again by itself each time and the robot stood still, but no program was
  asking it to move. The wait hasn't been tested against a command on a real robot yet.

Drive only where a runaway robot is safe, stay within reach, and be ready to pick it up.
The infrared sensors do not stop the robot, and it can't see stairs or table edges.

**Picking it up may not stop the wheels at once.** In one test they ran on for about 5 seconds
by eye. Hold it by the body and keep fingers off the wheels.

## When a program chooses the way

Remote control has a person watching every move. A program that explores doesn't, so it needs
more. This goes for [our exploration
program](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/README.md) too:

- Close off the floor with walls, furniture or boards. A software limit can't stop the
  robot while Bluetooth is down. In our exploration run the limit even lay beyond the walls of a
  narrow part of the floor, where it could not have helped.
- An adult within reach the whole time, and nobody else on the floor.
- No stairs, cables, rug edges, and nothing dark or low that infrared may miss.
- A time limit, and a stop as soon as packets stop coming, the robot is lifted, or the
  wheels and the heading disagree.
- **Finding obstacles with printed tags is not a safety function.** The camera sees only what
  carries a tag on the side facing it, and no real robot has steered by tags yet. Feet, pets and
  stairs have none.
- 0.12 m/s or slower with a phone on top.
- Nothing runs without a recording. Our first exploration run left its map, and because
  nothing had been saved, the cause could never be settled.

## Bluetooth and network

- In our tests Dash accepted a connection without pairing. The driver takes the first Dash it
  finds, so give `address` when there are several.
- ROS 2 has no password either: see
  [Keep robots apart on one network](install.md#keep-robots-apart-on-one-network).
- The phone app streams its camera over Wi-Fi. Use a private network.
