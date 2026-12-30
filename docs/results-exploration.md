# Results: the exploration run of 2026-12-26

One Dash, one iPhone 13 held on by rubber bands, 90 seconds. The robot chose its own way with
frontier exploration and steered by its own odometry. **No tape measure.** The phone's pose was
recorded and not used. This page is about the first recorded run, whose data is published. [Five
later runs](#five-more-runs) used the same way of choosing goals.

![Covered cells, goals, and the paths by odometry and phone](assets/map-run2.png)

*Green is where the robot's body has been, not what a camera saw. The phone's path is turned to
fit the odometry over the whole run, which makes the two look closer than the test further down.*

## The question

An earlier run left its map after an unknown time. A likely cause was found in the code: positions
were in the robot's own axes, but the heading counted from where it started. If it starts facing
the wrong way, such a robot drives away from its goals. One line was changed. Before the run we
wrote down:

| | |
|---|---|
| Prediction | Gain between 0.87 and 0.98; ends by the time limit |
| Supports the fix | Gain of 0.7 or more over at least 30 s, limit of the map not passed |
| Refutes it | Gain of 0 or less |
| Anything else | No verdict |

*Gain* is how many metres the robot gets closer to its goal per metre it drives: +1 is straight
towards it, -1 straight away. It is the median over windows of half a second in which the robot
moved more than 3 cm.

The result supports the fix. The gain was 0.999, a little above the predicted range. Without the
fix, the simulation gave -1.0 from the same start heading. The run doesn't prove what went wrong
the first time, because the first run wasn't recorded.

## Numbers

| What | Result | By |
|---|---|---|
| Gain | 0.999, median of 14 windows, lowest 0.87 | Odometry |
| Gain seen by the phone | 0.960 and 0.995 for the two parts of the run | Phone, axes from the other part |
| Ended by | Time limit, 90 s | |
| Covered | 186 cells of 5 cm = 0.47 m² | Odometry |
| Path | 2.2 m, 18 goals | Odometry |
| Farthest from the start | 0.41 m along one axis; the stop was set at 0.65 m | Odometry |
| Turning on the spot | 67 of 90 s, 75% | Commands sent |
| Returned to an earlier place | Never | Odometry |

The robot covers little because it mostly turns: the nearest goal is often behind it. An improved
rule is [ready but only simulated](experiments.md#3-frontier-exploration).

The run used an earlier version of the program in
[exploration/](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/README.md), with
an older copy of the driver. The present version makes the same 1,782 decisions from the same
sensor data. It hasn't driven a real robot.

## Phone against odometry

ARKit's axes point wherever the phone did when its app started. The angle to the robot's axes has
to be measured in every run. To test it fairly, we took it from one part of the run and measured
the distance between the two paths in the other part:

| Angle from | Angle | Tested on | Distance apart, median | At most |
|---|---|---|---|---|
| 10 to 45 s | 184.6° | 45 to 90 s | 4.2 cm | 7.4 cm |
| 45 to 90 s | 180.1° | 10 to 45 s | 2.0 cm | 3.9 cm |

- Fitting and testing on the same data would have said 0.8 cm. That fit has more freedom, and
  it has seen the answers.
- The first 10 s are left out. While the robot turned for the first time, the phone's position
  shifted by about 5 cm. We don't know why; the phone may have slipped.
- The phone measured 2 to 3% less distance than the robot. Which is right is unknown.
- **Agreement is not accuracy.** Both could be wrong together. Only a tape measure or a fixed
  camera could tell, and this run had no tape readings.

## Wheels alone

The robot reports a position, and it also reports the raw encoder ticks. Working out the path from
ticks alone shows how much depends on the distance between the wheels, the track width:

| Heading from | Distance from the robot's own position at the end |
|---|---|
| The robot's own heading | 0.9 cm |
| Wheels, track width 94 mm | 6.8 cm |
| Wheels, 98 mm | 10.5 cm |
| Wheels, 90 mm | 19.0 cm |

Four millimetres matter, because the robot turned about 1,770° in total. This says how well the
calculation matches the robot's own, not which one is true.

## Something close by

At 42 s the front infrared sensor read 48. Our program marks an obstacle from 60 and turns away
from 100, so it did nothing. By an earlier rough calibration, 48 means about 10 cm. The robot
turned away because its next goal lay elsewhere.

## Five more runs

Later the same day the robot explored again, with the program set to a floor of 2.0 m instead of
1.8 m. The steering was the same in all runs; the infrared limits were lower in two of them and
were never reached. Another attempt ended because the robot had sent nothing for half a second.
These recordings are not published.

| Run | Ended by | Gain | Cells | Turning | Path | Front infrared, highest |
|---|---|---|---|---|---|---|
| 1, described above | Time limit, 90 s | 0.999 | 186 | 67 s | 2.2 m | 48 |
| 2 | Time limit | 0.999 | 170 | 70 s | 2.0 m | 2 |
| 3 | Time limit | 0.998 | 189 | 67 s | 2.2 m | 4 |
| 4 | "Bump or stall", 36 s | 1.000 | 95 | 28 s | 0.8 m | 1 |
| 5, infrared limit 30 | Time limit | 0.981 | 163 | 69 s | 2.1 m | 4 |
| 6, infrared limit 30 | "Turned without its wheels", 32 s | 1.000 | 99 | 26 s | 0.7 m | 7 |

- The steering works repeatedly. Four runs of 90 s, gain 0.98 or more in each. By odometry
  only, as before.
- The simulation promises too much area. On a floor of 2.0 m, 80 simulated runs covered 190 to
  344 cells; the three real ones 163 to 189. The simulated robot drives about 15% faster between
  its turns, which explains part of it.
- The stop after a bump works. In run 4 the robot reported a bump or stall while it turned on
  the spot. The stop command went out within 20 ms, and 0.2 s later the robot stood. Whether it
  touched anything is open: neither its own motion sensor nor the phone's shows a clear knock.
- Something turned the robot in run 6. Its heading ran 23° ahead of its wheels within half a
  second, the phone saw the same, and the rear infrared sensor was at its maximum just before. The
  robot did *not* report a bump. The program noticed by comparing heading and wheels, and stopped.
- Obstacles were neither marked nor avoided, although there were some on the floor. [Seeing
  obstacles](obstacles.md) explains what follows from that.

## The run in the replay

![The map growing as the robot explores, with the paths from wheels and phone](assets/demo-replay.gif)

This isn't video. It's drawn from the recording of a later run, from 19:28 the same day. That run
used the same program as run 6, set to a floor of 2.0 m and an infrared limit of 30. It isn't
counted in the six runs above or anywhere else in these documents, and its recording isn't
published. We picked it for the picture, and it isn't typical in how close the two lines lie.

| What | Result |
|---|---|
| Ended by | Time limit, 90 s |
| Gain | 0.999, median of 12 windows, lowest 0.89 |
| Covered | 171 cells, 0.43 m² |
| Turning on the spot | 69 s, 77% |
| Path | 2.1 m |
| Phone against odometry, not aligned | Median 1.3 cm, 2.3 cm at the end, at most 3.7 cm |
| Phone against odometry, tested like run 1 | Median 2.0 and 1.9 cm, at most 3.8 cm |

The row "not aligned" is partly luck. The phone's path is drawn in ARKit's own axes and only moved
to the same starting point. In this run those axes were within 2° of the robot's. In run 1 they
were off by about 180°, and the same comparison there gives 87 cm at the end. The last row is the
fair one, and it looks much like run 1.

As before, there was no tape measure, so this shows that phone and wheels agree and not that either
is right. The front infrared sensors never read more than 7. Nobody noted whether there were
obstacles on the floor.

## The run in the demo

![Dash exploring a floor by itself, filmed by a fixed camera, next to its growing map](assets/demo-exploration.gif)

The video above, also in the
[README](https://github.com/cnpcshangbo/wonder_dash/blob/main/README.md#demo), plays at 8 times
real speed and 2 times for the end. The map and the yellow line come from the robot's own odometry
alone; the blue line is the path the phone measured, turned to fit and not used for steering. It
shows a run from 2026-12-27. It isn't counted in the six runs above or anywhere else in these
documents, and its recording isn't published. The floor was filmed by a fixed camera, and the map
beside it was drawn afterwards from the recording. Both were lined up by the motion of the wheels.

| What | Result |
|---|---|
| Ended by | "Bump or stall", after 103 s. Up to 360 s were allowed |
| Covered | 177 cells, 0.44 m² |
| Infrared limit | 30, for marking an obstacle and for backing away |

It's the first recorded run in which infrared marked an obstacle. After 1 minute 32 seconds the
front sensors saw the foot of a stand. Dash backed away, but only by 1 to 2 cm, and then turned
close beside the stand. There it got caught, reported a bump and stopped by itself. So infrared
noticed the stand, and Dash ran into trouble with it anyway.

An older version of the program drove here. The one in this repository marks obstacles from 60 and
backs away from 100, so it reacts later. It hasn't driven a real robot.

## The run in three views

![Dash exploring in three views: a fixed camera, the phone on the robot, and the growing map](assets/demo-three-views.gif)

The video above, also linked from the
[README](https://github.com/cnpcshangbo/wonder_dash/blob/main/README.md#demo), plays at 4 times
real speed and shows an earlier run of the same day. It isn't counted anywhere else either, and
its recording isn't published. The video stops after 64 seconds, because the fixed camera was
moved later in the run. The table is about all of it.

| What | Result |
|---|---|
| Ended by | No data from the robot for 0.5 s, after 131.5 s. The stop was confirmed |
| Covered | 240 cells, 0.60 m² |
| Path | 3.39 m |
| Infrared limit | 30. No obstacle was marked |

The rule was the same, always to the nearest edge of the covered floor. Printed tags stood along the
walls, and the phone filmed them, but nothing on the robot used them.

The robot reported a bump 3.4 s after the start, for 1.24 s, while it turned on the spot. The
video shows it on open floor at that moment, with nothing beside it, so we take it for a false
report. This older version of the program stopped only for reports longer than 2 s and drove on.
The one in this repository would have ended the run there.

## Two runs in the evening

Two more runs followed on 2026-12-27. They used newer versions of the program than the one in this
repository, and their recordings aren't published. Dash didn't steer by the printed tags in either.

| What | First run | Second run |
|---|---|---|
| Next goal | The nearest edge | Most new floor per second, a new rule |
| Floor setting | 2.0 × 2.0 m | 3.0 × 3.0 m |
| Ended by | Time limit, 300 s | Contact with a printer, after 79 s |
| Covered | 497 cells, 1.24 m² | 528 cells, 1.32 m² |
| Path | 7.3 m | 5.3 m |
| Turning on the spot | 75% of the time | 36% |
| Printed tags found | Six: 1 to 6 | Three: 2, 3 and 6 |

This doesn't settle which rule is better. The floor setting changed too, and each run was done once.

**Tags.** During the first run 1,757 pictures from the phone were searched while Dash drove. The
farthest tag was read from 2.7 m; the black square of each is 65 mm wide. Two of our eight printed
tags never turned up; they were probably out of sight. Nobody has measured where the tags really
stand. In the phone's own map four tags around the room ended up 9 to 13 cm from where they had
been while Dash was still waiting to start, as if that map had turned by 2 to 4 degrees. We can't
tell which of the two places is right. Repairing such errors is what a [loop
closure](apriltag-loop-closure.md) is for, and there was none. In the second run no picture was
searched for about a minute, because of a fault in that version.

**The printer.** The second run ended when Dash drove straight into its side. The tag was on the
front. Front infrared never read more than 19 of 255 in the last seconds, and the limit was 30. The
wheels turned, the robot didn't, and the program noticed that and stopped.

**Bluetooth.** The connection held in both runs. Before the first one it had dropped once, 2.6 s
after connecting, and came back by itself. The robot's data had gaps of up to 0.5 s in the first
run and 0.7 s in the second.

## What these runs do not show

- That the map is right. Nothing was checked against the real floor.
- That the method avoids obstacles. It doesn't.
- SLAM. Nothing corrected the odometry, and there was no loop closure.
- That it works on another robot.

## How the numbers were worked out

From the recording in
[data/frontier-run2](https://github.com/cnpcshangbo/wonder_dash/blob/main/data/frontier-run2/README.md).
Check them yourself; it needs nothing but Python:

```bash
python3 tools/analyze_exploration.py data/frontier-run2
```

With `--svg map.svg` it also draws the map above. How it works:

- Gain: every 0.5 s take the position *p* and the goal *g*. For two readings in a row with the
  same goal: (|p₁ − g| − |p₂ − g|) ÷ |p₂ − p₁|. Leave out steps under 3 cm. Take the median.
  Positions between two packets are interpolated. One step is right at the limit, so another way
  of reading positions gives 12 or 13 windows instead of 14; the gain stays 0.999.
- Covered cells: count the cells of 5 cm in a square of 5 × 5 around the robot's centre, at
  every position. That is about the size of the robot.
- Angle between phone and robot: write positions as complex numbers: *p* from the robot, *q*
  from the phone at the same moment. Subtract the mean from each. The angle is that of the sum of
  conj(p) · q. No scale is fitted.
- Distance between the paths: turn and move the phone's path by the angle and offset found in
  the *other* part of the run. Compare 20 times a second. The robot's packets arrive about 0.05 s
  after the phone's pictures, which is allowed for.
- Wheels alone: with left and right movement *l* and *r* since the last packet and track width
  *w*: turn by (r − l) ÷ w and move by (l + r) ÷ 2 in the middle direction.
