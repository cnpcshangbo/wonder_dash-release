---
title: wonder_dash
---

# wonder_dash

Drive a Wonder Workshop Dash robot from ROS 2. Strap a phone to it with rubber bands, and you can
teach and test odometry, mapping and exploration with the pair. There's nothing to build.

![Dash exploring a floor by itself, filmed by a fixed camera, next to its growing map](assets/demo-exploration.gif)

This is a real run from 2026-12-27. Dash picks its own way and drives to the nearest edge of the
floor it hasn't covered. Watch the end: it gets caught at the foot of a stand, reports a bump and
stops by itself. An earlier version of the program drove here, not the one in this repository. [More about this run](results-exploration.md#the-run-in-the-demo), and
[the same day in three views](results-exploration.md#the-run-in-three-views).

**This is not a SLAM system yet.** The map rests on odometry alone, and nothing corrects its drift.

> If the program crashes or Bluetooth drops while Dash moves, expect it to keep moving. Stay
> within reach and read [Safety](safety.md) before the first drive.

## Start here

- [Install](install.md) and the [Quickstart](https://github.com/cnpcshangbo/wonder_dash#quickstart)
  in the README
- [Hardware](hardware.md): the robot, the phone, the rubber bands
- [Safety](safety.md): when the robot stops by itself, and when it doesn't
- [Interfaces](interfaces.md): every topic, service, action and setting

## Results

- [Measured results](results.md): the numbers, and how sure we are of each
- [Exploration runs](results-exploration.md): the recorded runs, one by one
- [Driver tests](results-driver.md): where the default settings come from

## Learn, teach, research

- [Experiments](experiments.md): step-by-step experiments with a question each
- [What students learn](learning.md): the ideas behind them
- [Course](course.md): a route in ten modules
- [Seeing obstacles](obstacles.md): how the phone's camera finds tagged obstacles
- [AprilTag loop closure](apriltag-loop-closure.md): the plan for the first loop closure
- [Research directions](research-directions.md): open questions, none of them answered here

## The project

- [Architecture](architecture.md): the packages and the folders outside them
- [Hardware checklist](hardware_checklist.md): what still has to be measured
- [Repository](https://github.com/cnpcshangbo/wonder_dash): code, issues, contributing

This project is unofficial. It isn't affiliated with, endorsed by or supported by Wonder Workshop.
