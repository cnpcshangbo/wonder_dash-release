---
title: Course
---

# A robotics course without building a robot

A route through mobile robotics that spends its time on algorithms and experiments, not on
assembly. **It is a proposal. Nobody has taught it yet**, and some modules wait for software that
doesn't exist yet; the table says which.

For students who can write simple Python programs: upper secondary school, a first university
course, or a club. For younger children, use it as a demonstration that an adult runs.

## Why the risk is low

| Usual trouble | Here |
|---|---|
| Weeks go into assembly, soldering and wiring | The robot comes assembled. The phone is held on with rubber bands |
| A broken part stops a team | The simulated robot takes the same commands, so the programming goes on |
| Every robot behaves differently because it was built differently | Same robot for everyone. Each still needs its own calibration, and that is module 3 |
| Fast or heavy robots | 0.8 kg, and the driver limits it to 0.2 m/s |
| The course depends on a big result at the end | Every module ends with a measurement of its own |

Low isn't zero. Plan for these:

| What can happen | What to do |
|---|---|
| The robot keeps driving when Bluetooth or the program fails | Closed-off floor, an adult or partner within reach. Read [Safety](safety.md) with the students |
| New Bluetooth connections drop; five of our first ten did, and three of five on 2026-12-28 | Allow time, start again. The driver waits 3 s before it moves |
| Two teams drive each other's robots | One network number per team, and each robot's own `address`. See [Install](install.md#keep-robots-apart-on-one-network) |
| Many robots in one room | Not tried. Test it before the first lesson |
| The maker changes the robot's software | Dash's protocol isn't official. Test after every update of the robot |
| Phones film the room and stream it over Wi-Fi | Private network, school-owned phones, permission first. Modules 1 to 5 need no phone |

## What a team needs

One Dash, one computer with Bluetooth LE, about 2 × 2 m of floor that can be closed off, a tape
measure, painter's tape, white and black paper, and a piece of wood. From module 6 on also a
phone; only the iPhone 13 has been tried. From module 7 on also printed AprilTags. Two or three
students per robot is our guess. [Hardware](hardware.md) has the details.

## Modules

| # | Module | Ends with this measurement | Needs | Ready today? |
|---|---|---|---|---|
| 1 | Talk to a robot: topics, services, actions | Gap between start and end of a square in the simulator | Simulator | Yes |
| 2 | First drive, and how it stops | How far it rolls on, for each way of stopping | Robot | Yes. We've timed the stop after the last command; how far it rolls on has yet to be measured with a tape |
| 3 | How far did it really go? Odometry | Five squares: the real gap next to the one `odom` claims | Robot | Yes. We haven't done all of it with a tape ourselves |
| 4 | What does infrared see? | Reading against distance, for three surfaces | Robot | Yes. We have one rough run |
| 5 | Where to go next? Frontier exploration | Cells covered in 90 s | Simulator, then robot | Yes for the simulator. On a real robot, other versions of our program did four full runs of 90 s and one of 300 s |
| 6 | Two answers to "where am I?" Wheels and phone | Distance between the two paths, on the half that wasn't used for fitting | Robot, phone | Yes with our recording. With your own phone: nobody has repeated it |
| 7 | AprilTags: see an obstacle, recognise a place | Tag positions against a tape. Once loop closure works: the error at tape crosses, before and after the correction | Robot, phone, printed tags | Obstacles: a newer version of the program than the one here has found tags from the driving robot. Nobody has checked their places with a tape, and steering around obstacles is only simulated. Recognising a place: planned |
| 8 | Combine sensors, and know how sure you are | How uncertain the robot says it is, against its real error at tape crosses | Recordings with tape readings | Planned |
| 9 | Bundle adjustment: move camera and tags together until the pictures fit | Pixel error of sightings kept back for the test, and distances between tags against a tape | Calculated tag corners, then recordings with tape readings | Planned. No program yet, and `tags.py` doesn't record the corners it would need |
| 10 | Learn to explore: reinforcement learning | Cells covered, next to those of the best simple rule in the same time | Simulator | Idea |

Modules 1 to 4 make a short course that depends on nothing that is missing. Each module takes one
or two sessions, by estimate. [Experiments](experiments.md) has the procedures and
[What students learn](learning.md) the ideas behind them.

### 1. Talk to a robot

- Do: Start the simulated robot with the
  [Quickstart](https://github.com/cnpcshangbo/wonder_dash/blob/main/README.md#quickstart). List
  its topics, watch `odom` and send it 0.5 m forward. Then write a program that drives a square
  with the two actions.
- Hand in: the program, a plot of the path from `odom`, and the gap between its start and its end.
- Think about: the path closes to about a millimetre. The simulated robot never slips, so where
  does that millimetre come from? What will a real floor add?

### 2. First drive, and how it stops

- Do: Drive the real robot from the keyboard. Try each way of stopping it: let go of the key,
  emergency stop, pick it up, end the program.
- Hand in: a table of what stopped it and how far it rolled on.
- Think about: which of these can the driver still do when Bluetooth is gone? None, and that is
  the lesson.

### 3. How far did it really go?

- Do: Find the length of one encoder tick with a tape, then drive a 0.5 m square five times and
  measure the real gap to the start each time.
- Hand in: tick length with its uncertainty; all five gaps next to what `odom` claimed.
- Think about: the driver stops when its own odometry says so. Why can that number never show an
  error?

### 4. What does infrared see?

- Do: Record a sensor while backing away slowly from white paper, black paper and wood. Fit a
  curve for each.
- Hand in: the three curves, and the farthest distance at which each surface is still seen.
- Think about: a dark wall should reflect less, so the robot may notice it later. Which error is
  dangerous, too near or too far?

### 5. Where to go next?

- Do: Keep a grid of 5 cm cells: unknown, free or occupied. Pick the nearest free cell that
  touches the unknown, drive there, repeat. Start in the simulator, where the floor is empty. [Our
  program](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/README.md) is there to
  compare with, or to start from.
- Hand in: the map, the cells covered in 90 s, and how that time divides into driving and
  turning.
- Compare: in our runs the robot spent three quarters of the time turning on the spot, because
  the nearest cell was often behind it. Can you do better? Write down your prediction before you
  test it.

### 6. Two answers to "where am I?"

- Do: Drive with the phone on and record both paths, or take [our
  recording](https://github.com/cnpcshangbo/wonder_dash/blob/main/data/frontier-run2/README.md).
  The paths have different axes: find the angle between them from one half of the run, and test it
  on the other half.
- Hand in: the distance between the paths over time, on the half that wasn't used for fitting.
- Think about: if they agree, are they right? What would a tape measure add?

### 7 to 10. Not ready

The first half of module 7 can be tried with paper, tape and a phone: [Seeing
obstacles](obstacles.md). The rest is planned: [AprilTag loop closure](apriltag-loop-closure.md)
and [research directions](research-directions.md). For reinforcement learning there is one useful
piece already: the simulated robot in `fake.py` works without ROS and can run faster than real
time. `simulate.py` in
[exploration/](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/README.md) adds
walls and boxes. An environment for training still has to be written.

#### 9. Bundle adjustment, in outline

It comes after loop closure, which gives it a good start, and after module 8, because everything
depends on how far each sensor is trusted. [The idea](learning.md#bundle-adjustment).

- Do: Invent a drive with six tags, and calculate where their corners appear in each picture; no
  images are needed. Add half a pixel of noise to the corners and some drift to the odometry. Now
  forget the true positions. Run the pose graph from module 7, then find each tag's height and
  facing direction, trying several starting angles: a small flat tag can look nearly the same at
  two different tilts. From there, refine path and tags together with least squares, for example
  SciPy's `least_squares`. The first picture stays fixed, and odometry links neighbouring
  pictures, because some show no tag. Then:
  - Shift one sighting in twenty by up to 80 pixels and solve again. Now give each corner that fits
    badly less weight, solve once more, and repeat until the positions hardly change. The weights of
    the odometry stay as they are. Write that loop yourself: the robust costs built into
    `least_squares` can get stuck here.
  - Set up a single step of the solution (the normal equations) and solve it twice, as a full matrix
    and with a sparse solver such as SciPy's `spsolve`. The answers must agree. Plot both times for
    50 to 400 pictures.
  - At the end take a real recording, and keep some sightings back for the test.
- Hand in: the largest position error of odometry, pose graph and bundle adjustment on the same
  invented drive, also with the shifted sightings, before and after reweighting; the plot of the
  times; the reprojection error of the sightings kept back; the distances between the real tags,
  next to those from a tape.
- Think about: make every tag 2% too large and solve again, once with odometry and once with hardly
  any. What do the pixels say? What would a tape say?
- Missing today: the program, and a recording that holds the corners in pixels.

## Grade the evidence, not the robot

- A prediction written down before the run counts; one written afterwards doesn't.
- All runs are reported, not the best one.
- Every distance says how it was measured.
- A failed run with a recording and an explanation is worth more than a success without one.

## Before the first lesson

1. Work through modules 1 to 4 yourself, with the robots and computers the class will use.
2. Start all robots at once in the classroom, and check that each answers only to its own team.
3. Close off the floor, and try whether the robot can push its way out.
4. Get permission for phones and cameras.
5. Charge the robots, and keep one spare.
