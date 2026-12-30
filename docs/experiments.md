---
title: Experiments
---

# Experiments

Six experiments for a robotics course or a first research project. Each has a question, a
procedure, a way to analyse the data, and an honest status.

| # | Experiment | Question | Needs | Status |
|---|---|---|---|---|
| 1 | [Odometry](#1-odometry-calibration) | How far did it really go? | Robot, tape | Procedure ready. Our own runs lack the tape |
| 2 | [Infrared](#2-infrared-and-obstacles) | At what distance does it see an obstacle? | Robot, tape, paper | Procedure ready. We have one rough run |
| 3 | [Exploration](#3-frontier-exploration) | Which place should it visit next? | Simulator, then robot | One rule: four runs of 90 s, one of 300 s. The other: only simulated |
| 4 | [Phone](#4-phone-against-odometry) | Do two position sensors agree? | Robot, phone | Done, in the same runs |
| 5 | [Obstacles](#5-obstacles-with-the-phones-camera) | From where does the camera find a tag? | Robot, phone, printed tags | Program ready. Tags found in a real run, nothing measured with a tape |
| 6 | [Loop closure](#6-apriltag-loop-closure) | Does recognising a place reduce the error? | Robot, phone, printed tags | Planned |

There's no SLAM here yet: experiments 1 to 5 build and test the parts, and 6 is the first step
that corrects a position.

## Rules for every experiment

1. Read [Safety](safety.md), also the part about programs that choose their own way.
2. Write the prediction first, with a number, and what would prove you wrong.
3. Change one thing at a time.
4. Record everything, including runs that fail. A run without a recording doesn't count.
5. Measure the truth separately. The robot can't find its own error. Use a tape, floor marks
   or a fixed camera.
6. Repeat. At least five times for a claim about accuracy. Report every run, not the best one.

For each run keep: date, what changed, prediction, floor and its measurements, the exact program
and settings, the recording, the tape readings with the person who took them, and why the run
ended.

Without a robot, start the simulated one as in the
[Quickstart](https://github.com/cnpcshangbo/wonder_dash/blob/main/README.md#quickstart). It has an
empty floor, no wheel slip and no phone, so it is good for testing programs and useless for
measuring accuracy. Or work on [our recorded
run](https://github.com/cnpcshangbo/wonder_dash/blob/main/data/frontier-run2/README.md):
experiments 1, 3 and 4 can be analysed with it.

## 1. Odometry calibration

The driver adds up small wheel movements to know where it is. How wrong is that, and
which of its constants causes the most error?

Before you start, predict the gap between start and end after a 0.5 m square, in centimetres.

Then:

1. Measure the length of an encoder tick with a tape, and the track width from a long turn. The
   [hardware checklist](hardware_checklist.md) describes both, under A3 and "Calibrating turns".
2. Mark the start with a tape cross and a line for the direction.
3. Start the recording. It keeps running until you press Ctrl-C:

   ```bash
   ros2 bag record /dash/odom /dash/imu /dash/joint_states
   ```

   In a second terminal, drive one side and one corner. Do both four times for a square:

   ```bash
   ros2 action send_goal /dash/drive_distance \
     wonder_dash_msgs/action/DriveDistance "{distance: 0.5}"
   ros2 action send_goal /dash/turn wonder_dash_msgs/action/Turn "{angle: 1.5708}"
   ```

4. Measure the real gap, forwards and sideways. Do five squares to the left and five to the right.

Now compare the real gap with the one `odom` claims. Are the gaps of the left and the
right squares mirror images? Then the robot turns too far, or not far enough, at every corner. If
they are not, it also curves while driving straight. Driving both ways to tell these apart is the
idea of a well-known test by Borenstein and Feng (1996).

What counts as a result: ten gaps measured with a tape, the spread as well as the mean, and the
same again after correcting one constant.

What we have so far: the tick is 0.192 mm, give or take 0.005, from one camera measurement. One
0.5 m square, by odometry only. And from the exploration run, the effect of the track width on a
path of 2.2 m with about five full turns:

| Track width assumed | End of the path, compared with the robot's own position |
|---|---|
| 90 mm | 19.0 cm away |
| 94 mm | 6.8 cm away |
| 98 mm | 10.5 cm away |
| None: the robot's own heading instead | 0.9 cm away |

The formula is in [Results](results-exploration.md#how-the-numbers-were-worked-out), the ticks are
in
[data/frontier-run2](https://github.com/cnpcshangbo/wonder_dash/blob/main/data/frontier-run2/README.md).
Find the track width that fits best, then ask whether the fit makes it true.

## 2. Infrared and obstacles

From what distance does the robot see a white, a black and a wooden obstacle?

Predict, for each surface, the distance at which the sensor first notices it.

Put the obstacle upright, start with the robot touching it, and back away slowly while recording
`/dash/odom`, `/dash/range/front_left`, `/dash/range/front_right` and `/dash/range/rear`. The
procedure and our first numbers are in the [hardware
checklist](hardware_checklist.md#calibrating-the-infrared-sensors).

Plot the raw value against distance for every surface. Light spreads out, so try
*value = k ÷ distance²*. With one obstacle we found k between 4500 and 5300, with the distance in
centimetres. Then choose a limit at which the robot should stop: how far can it still roll, and
how far away is a *black* wall at that value?

What counts as a result: three runs per surface, the distance at which each was noticed in the
worst of them, and a limit with a reason.

We have one obstacle and one run. In one exploration run the sensor read 48 with something
roughly 10 cm ahead, and the program did nothing, because its limit was 60. In five later runs,
two of them with the limit at 30, the front sensors never read more than 7, although there were
obstacles on the floor. Nobody had measured where they stood, so we can't tell a sensor that
missed them from a robot that never came close. Measure the obstacles before the run, and do
this experiment first.

A run on 2026-12-27 did mark the foot of a stand, with the limit at 30, and the robot
[got caught on it all the same](results-exploration.md#the-run-in-the-demo).

Infrared is only a helper here. It sees a hand's width far, and light surfaces better than
dark ones. The plan is to find obstacles with the [phone's camera](obstacles.md).

## 3. Frontier exploration

Where should a robot go next to see the most new floor in 90 seconds?

The method comes from Yamauchi (1997). Divide the floor into cells of 5 cm: unknown, free or
occupied. A *frontier* is a free cell next to an unknown one.

```text
repeat until the time is up:
    mark the cells under the robot as free
    if there is no goal, or the goal is closer than 8 cm:
        goal = the nearest frontier that is more than 15 cm away
    turn towards the goal; drive when it is less than about 30 degrees off
```

Our program is in
[exploration/](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/README.md). It is
plain Python, not a ROS 2 node, and runs without a robot:

```bash
python3 exploration/explorer.py --floor 1.8 --fake
```

> **Important.** **This version of the program has not driven a real robot.** The real runs used
> other ones. The tests show the same decisions and commands for the same sensor data, and nothing
> more.

The method is also short enough to write yourself: read `/dash/odom`, publish `/dash/cmd_vel` at
20 Hz.

Predict the number of cells covered and the seconds spent turning on the spot.

What to do:

1. Start with the simulated robot, with our program or your own. Your own must end the run on:
   time limit, leaving the map, half a second without `odom`, or a key press. Test each of them
   before a real robot moves.
2. Test the steering from several start headings, at least 0°, 90° and 180°. In our first real
   run this was the likely fault; at 0° it stays invisible.
3. Mark the start with a cross. Close off a clear square of at least 1.8 × 1.8 m.
4. Run it on the real robot, with an adult in reach, recording everything. Our program always asks
   for 0.12 m/s. Do not let your own go faster than that with a phone on top.
5. Measure the real end position with a tape.

Three things to work out:

- Gain: metres closer to the goal per metre driven. Close to +1 means the steering works; -1
  means it drives away.
- Coverage over time, not only at the end.
- Where the time went: turning on the spot, or driving.

[`tools/analyze_exploration.py`](https://github.com/cnpcshangbo/wonder_dash/blob/main/tools/analyze_exploration.py)
works all of this out and draws the map. For a recording of our program:

```bash
python3 exploration/export.py runs/<your run> data/my-run
python3 tools/analyze_exploration.py data/my-run
```

We've done four real runs of 90 s with the nearest goal: gain 0.98 to 1.00, 163 to 189 cells, 74
to 77% of the time turning on the spot. Two more were stopped early. A run of 300 s covered 497
cells, with 75% turning. Details in [Results](results-exploration.md).

Now change one thing. The nearest goal is often behind the robot. What if it takes the goal it can
*reach soonest*, turning included?

*cost = distance ÷ driving speed + angle to turn ÷ turning speed*

| In 90 s, floor of 2.0 m | Nearest, 80 simulated runs | Nearest, 3 real runs | Soonest, 80 simulated runs |
|---|---|---|---|
| Cells covered | 190 to 344 | 163 to 189 | 291 to 523 |
| Turning on the spot | 60 to 70 s | 67 to 70 s | 27 to 56 s |
| Path | 2.3 to 3.4 m | 2.0 to 2.2 m | 3.8 to 7.2 m |

`python3 exploration/simulate.py --floor 2.0` repeats the simulated columns in a few seconds, and
`--goals soonest` of the program selects the second rule.

**The last column has not been tested on a real robot.** And the simulation promises too much: all
three real runs covered less than the worst simulated one. In the middle it was 170 cells against
230, about a quarter less. So we don't expect 412 cells, the simulated median, from the second
rule either. Our prediction for its first real run on a floor of 2.0 m: 240 cells or more and at
most 55 s of turning supports the idea; 200 cells or fewer, or 61 s or more of turning, refutes
it; anything else decides nothing.

A third rule, *most new floor per second*, has driven the real robot once, for 79 s. It isn't in
this repository yet. [What happened](results-exploration.md#two-runs-in-the-evening).

To count as a result it takes both rules, same floor, same start, at least five runs each, in mixed
order so that an emptying battery doesn't favour one of them.

## 4. Phone against odometry

The phone works out its position from camera and motion sensors, the robot from its
wheels. How far apart are they, and what does that tell you?

Predict the median distance between the two paths after one minute.

Then:

1. Mount the phone and check its picture: [Hardware](hardware.md#mount-the-phone).
2. Start the recording of the phone (`imuninn record -o run.mcap`) and of the robot. Both
   recordings need a common clock. Check that before the run, for example with one quick turn that
   shows in both.
3. Stand still for 5 s, then drive a path with straight parts and turns: a square, or experiment
   3.
4. Measure the end position with a tape.

For the analysis:

1. The axes differ. ARKit's directions depend on where the phone pointed when its app started.
   Find the angle and offset that bring the paths together.
2. Do not test on the data you fitted. Take the angle from the first half, measure the
   distance in the second, then swap. In our run the fit alone said 0.8 cm, the fair test 2.0 and
   4.2 cm.
3. The camera doesn't sit on the point the robot turns around. When the robot turns on the spot,
   the phone moves on a small circle. Its radius tells you where the camera sits.
4. Compare both with the tape. Only this step says which one is better.

What counts as a result: the distance on data not used for fitting, plus tape readings for at least
five runs.

We have one run without tape, [with its
data](https://github.com/cnpcshangbo/wonder_dash/blob/main/data/frontier-run2/README.md): median
2.0 and 4.2 cm, at most 7.4 cm. Five later runs look alike. In an earlier 0.25 m square the phone
missed about 0.4 m of motion without any warning. So agreement in one run isn't a promise for the
next. We can't say that either sensor is better.

To go further, take the angle from only the first 20 seconds with driving in them. How much worse
does the rest get? A robot that wants to use the phone while driving has no more than that.
[`phone_map.py`](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/phone_map.py)
does it with one reading after the other, and [Seeing
obstacles](obstacles.md#how-a-tag-gets-onto-the-robots-map) shows how well.

## 5. Obstacles with the phone's camera

From what distance, and at what turning speed, does the phone find a printed tag? Is
it where the tape says?

Predict the farthest distance at which a 10 cm tag is still found, standing and while turning
at 0.4 rad/s.

What to do:

1. Print two tags, glue them upright on boxes and describe them in `tags.json`: [Seeing
   obstacles](obstacles.md#try-it).
2. Robot and phone stand still, a tag straight ahead at 0.3, 0.5, 1, 2 and 3 m. Record ten seconds
   each with `imuninn record`.
3. The same at 0.5, 1 and 2 m while the robot turns on the spot.
4. Then an exploration run with both boxes on the floor. Measure where they stand before it
   starts. Tags are only recorded.

`tags.py find` prints how often and at what distance each tag was found, and with
`--run` where it stands on the robot's map. Plot the share of pictures with the tag against the
distance. Compare the places on the map with the tape.

What counts as a result: the two farthest distances with the exposure time of the phone, and the
error of each box on the map in three runs.

In drawn pictures a tag of 10 cm is found up to 3.8 m away standing and 0.9 m turning, with a
focal length of 1500 pixels and an exposure of 1/60 s. Our phone reports nearly the same two
values, unless it's close to something bright. In a real run tags of 65 mm were read from up to
2.7 m, but by a newer version of the program with another detector, pupil-apriltags instead of
OpenCV. How often it finds them at each distance hasn't been tested yet.

## 6. AprilTag loop closure

Planned. Nothing has been measured yet.

When the robot sees a printed marker again, it knows that it has been here before.
Does that knowledge make its path more accurate, measured with a tape?

The full design, with stages, test and reasons why it may fail, is in [AprilTag loop
closure](apriltag-loop-closure.md). Its first stage needs only paper, tape and recordings, so a
class could do it before any of the software exists.

## If you repeat one of these

Results from a second robot are worth more to this project than more runs on ours, also when they
contradict us.
[Contributing](https://github.com/cnpcshangbo/wonder_dash/blob/main/CONTRIBUTING.md) says how to
report them.

## References

- J. Borenstein and L. Feng, "Measurement and correction of systematic odometry errors in mobile
  robots", *IEEE Transactions on Robotics and Automation* 12(6), 1996, pp. 869–880.
  [doi:10.1109/70.544770](https://doi.org/10.1109/70.544770)
- B. Yamauchi, "A frontier-based approach for autonomous exploration", *Proc. IEEE Int. Symp.
  Computational Intelligence in Robotics and Automation (CIRA)*, 1997, pp. 146–151.
  [doi:10.1109/CIRA.1997.613851](https://doi.org/10.1109/CIRA.1997.613851)
