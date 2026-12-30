# Exploration run of 2026-12-26

The recording behind [Results: the exploration run](../../docs/results-exploration.md). One Dash,
one iPhone 13, 90 seconds.

Time `t` is in seconds; 0 is when exploring began. The first 5 seconds, standing still, are
included. Lengths are in metres, angles in radians, counter-clockwise positive.

| File | Rows | Contents |
|---|---|---|
| `robot.csv` | About 25 a second | What Dash reported: position, heading, encoder ticks since the first row, infrared |
| `phone.csv` | About 60 a second | Phone position and the direction its camera points, in ARKit's own world |
| `goals.csv` | 18 | Each goal, and why a new one was needed |
| `program.csv` | About 20 a second | Where the program thought it was, and the speed and turn rate it asked for |
| `snapshots.csv` | 2 a second | Current goal and number of covered cells |
| `run.json` | | Settings, and the prediction written before the run |

Good to know:

- **The axes differ.** Robot and phone each have their own origin and direction. Finding the angle
  between them is an exercise, not a mistake in the data.
- `x`, `y` and `heading` in `robot.csv` are in the robot's own axes. `x` and `y` do not start at
  0; in `program.csv` they do.
- One encoder tick is about 0.192 mm, by one camera measurement, give or take 3%.
- `ir_1`, `ir_2` (front) and `ir_rear` are raw: 0 is nothing, 255 the most. The rear one is rarely
  exactly 0, here and in other runs, and we don't know why. An earlier version of this page blamed
  the phone. That doesn't fit, because the phone sits on the front. We have no picture from that
  day. But the recordings show its camera pointing the way Dash drove, and its lens in the same
  place, within about 3 cm, as on 2026-12-27, when the pictures show it on the front.
- In `phone.csv`, `z` points up. The recording app puts it that way; ARKit itself uses `y`.
- `tracking` is the app's tracking state. It stayed at the same value for the whole run, also
  while the position shifted by 5 cm.
- Phone times are when a picture was taken, moved to the computer's clock by the shortest delay
  seen. Robot times are when a packet arrived. Robot data run about 0.05 s behind the phone.
- There is no ground truth: nobody measured with a tape.

Left out: network and Bluetooth addresses, times of day, and a second kind of packet that contains
the level of the robot's microphone.

The program that ran was an earlier version of
[exploration/explorer.py](../../exploration/README.md), with an older copy of the driver. For the
same kind of files from your own run, use [exploration/export.py](../../exploration/export.py).
