# What students learn

The ideas behind the [experiments](experiments.md), what each looks like on this robot, and the
data it leaves behind. [Course](course.md) puts them in an order.

**This describes the content, not results: nobody has been taught with it yet.**

## Overview

| Topic | On this robot | Status |
|---|---|---|
| [Robot software](#robot-software) | Topics, services and actions with a real and a simulated robot | Available |
| [Odometry](#odometry) | Position from wheels, and how it goes wrong | Available |
| [Measuring honestly](#measuring-honestly) | Prediction first, separate truth, repeat | Available |
| [Range sensing](#range-sensing) | Infrared, which depends on the surface as well as the distance | Available |
| [Exploration](#active-exploration) | Choosing where to go next | Available: program, simulation and real runs. The second rule is only simulated |
| [Comparing sensors](#two-sensors-two-sets-of-axes) | Phone and wheels disagree | Done; data of one run and analysis available |
| [AprilTags](#apriltags) | See obstacles, recognise a place | Program for the first available. A newer version, not here yet, has found tags from the driving robot; steering by them is only simulated. The second is planned |
| [Sensor fusion](#sensor-fusion) | Combine sensors by how far each can be trusted | Planned |
| [SLAM](#slam) | Build a map and find yourself in it, at the same time | Planned. **This project does not do SLAM yet** |
| [Bundle adjustment](#bundle-adjustment) | Adjust the positions of camera and tags together, in pixels | Planned |
| [Reinforcement learning](#reinforcement-learning) | Learn where to go | Idea |

## Robot software

A robot program is many small programs that send each other messages. Students meet the three ways
of talking in ROS 2: *topics* for streams (`/dash/odom`), *services* for quick questions,
*actions* for things that take time (`/dash/drive_distance`). They also meet what screen programs
never teach: a command can arrive late, get lost, or keep a machine moving after the program has
died.

Afterwards they can write a program that drives a real robot, and explain what happens when it
crashes.

## Odometry

Count how far each wheel turned, add it up, and you know where you are, nearly. Small errors add
up, and errors in direction do the most damage: after 1 m, being 5° off puts you 9 cm to the side.

In our recorded run, assuming 4 mm more or less between the wheels moved the calculated end of a
2.2 m path by 13 cm. The robot had turned about five full circles in all on the way, left and
right added up.

Afterwards they can compute a path from encoder ticks, and find which constant causes which
error.

A common mistake: "It says 0.496 m, so it drove 0.496 m." The robot stopped *because* its own
number said so. That number can't reveal its own error.

## Measuring honestly

This is the thread through all experiments, and the part that carries over to any science:

- write the prediction down first, with what would prove it wrong;
- change one thing;
- measure the truth with something other than the thing you test;
- keep the runs that failed;
- never judge a model on the data it was fitted to.

The last one has a clear example here. Lining up the phone's path with the robot's, the fitted
data said 0.8 cm. Data not used for fitting said 2.0 and 4.2 cm.

Afterwards they can tell "it works", "it worked once" and "it should work" apart, also when
reading other people's results.

## Range sensing

The robot shines infrared light and measures how much comes back. Twice as far away, about a
quarter comes back. But a dark wall also returns less, so one number has two explanations.

Afterwards they can make a calibration curve, and choose a stopping distance for the worst
surface and not for the average.

## Active exploration

Most robot exercises say where to drive. Here the robot decides. The simplest rule goes to the
nearest edge of what it knows. It is a few lines long, works, and wastes most of its time turning
around.

That opens a real discussion: what is the *cost* of a goal? What is it *worth*? New floor is worth
something. Later, so is coming back to a known place, because that repairs the position. Trading
one against the other is what makes exploration *active SLAM*, which this project hasn't reached.

Afterwards they can write an exploration rule, predict what it changes, and test it against
another.

## Two sensors, two sets of axes

Phone and robot both say where they are, and at first the answers have nothing in common, because
each has its own zero and its own directions. Students find the turn that brings them together.
This is the first real use many will have for a rotation matrix, or for complex numbers.

Then the harder question: once they agree, are they right? In one of our runs the phone missed
about 0.4 m of motion and gave no warning.

Afterwards they can align two paths, and explain why agreement isn't accuracy.

## AprilTags

*A newer version of the program than the one here has found tags from the real robot. Steering by
them is only simulated, and recognising a place is planned.* A printed square with a number in it,
whose position relative to the camera can be computed from one picture. Students learn how a
camera turns metres into pixels, why size and distance matter, and why motion blur decides when a
robot can see. They also meet a question that is easy to skip: does an empty map mean that nothing
is there, or that nobody looked? The program for [seeing obstacles](obstacles.md) and the first
stage of the [design for loop closure](apriltag-loop-closure.md) can be tried with paper and tape
today.

## Sensor fusion

*Planned.* If one sensor says 1.00 m and another 1.10 m, the answer is not simply 1.05 m. It
depends on how far each can be trusted, and that has to be measured first. So fusion comes after
calibration. A good first exercise combines wheels and gyroscope for the direction only.

## SLAM

*Planned.* To draw a map you need your position; to find your position you need a map. SLAM
(simultaneous localization and mapping) solves both together, and *loop closure*, recognising a
place, is what removes the error collected on the way.

What exists here now is a picture of where the robot believes it has been. If its position is
wrong, so is the picture, and nothing corrects it. Seeing exactly what is missing is a good way
to understand what SLAM is for.

## Bundle adjustment

*Planned; nothing is implemented yet.* Every picture of a tag is a bundle of straight rays, from
the centre of the camera to the tag's corners. If all positions were right, each ray would cross
the picture exactly where the corner was found. They never are quite right. So take everything
that is unknown, where the camera was for each picture and where each tag is, and shift it all
together until the rays fit the pictures best.

"Best" is counted in pixels. From the assumed positions, calculate where a corner should appear,
and compare that with where it was found. The gap is the *reprojection error*. Least squares looks
for the positions that make the sum of its squares smallest.

How it differs from the pose graph planned for [loop
closure](apriltag-loop-closure.md#the-software):

| | Pose graph | Bundle adjustment |
|---|---|---|
| Gets | Each sighting, already turned into a distance and a direction | The corners as found in the picture |
| Error counted in | Centimetres and degrees | Pixels |
| Moves | Robot positions; in our design the tags too | Camera positions and all tags or points; the lens values too, if wanted |
| Work | Little | More, and it grows with the number of points |
| Good at | Spreading the error of a long drive | The last, fine correction |

They follow each other: loop closure brings the path roughly into place, bundle adjustment refines
it. From a bad start it can stop at a wrong answer.

Four ideas in it are useful far beyond robots:

1. Weights. Odometry between the pictures helps too, but it counts in centimetres. Half a pixel and
   half a centimetre can't be added until you say how far each can be trusted. With bad weights the
   result can be worse than the pose graph it started from.
2. Outliers. When errors are squared, one corner that is 50 pixels off counts as much as 2,500
   corners that are 1 pixel off. A robust cost function limits what a wrong one can do.
3. Tables that are nearly empty, or *sparse*. Least squares fills a table with a row for each
   measurement and a column for each unknown: how much does this pixel value change when that
   unknown changes? 300 pictures and six upright tags on a flat floor have 924 unknowns: x, y and
   heading for each picture; x, y, height and facing direction for each tag. A corner depends on
   only seven of them, so more than 99% of the table is zeros. A solver made for such tables needs
   far less time for each step.
4. A small error isn't the truth. Type in a tag size that is 2% too large, and the whole map grows
   by 2%, while the rays fit exactly as well as before. Only odometry or a tape can notice.

Does it need a graphics card? Not here: a few hundred pictures with a handful of tags is a small
problem for an ordinary processor. Graphics cards pay off with [thousands of pictures and very many
points](https://doi.org/10.1109/CVPR.2011.5995552). The standard overview of the method is [Triggs
and others, 2000](https://doi.org/10.1007/3-540-44480-7_21); it is written for specialists.

Afterwards they can write down the reprojection error of one corner, say what bundle adjustment
does that a pose graph doesn't, and explain why a small error in pixels doesn't prove that a
position is right.

## Reinforcement learning

*Idea; nothing exists yet.* Instead of writing the rule, let the robot learn it by trying, with a
score for each result. As an exercise:

| Part | Could be |
|---|---|
| What it sees | The grid around the robot, and its heading |
| What it can do | Choose one of the frontiers |
| Score | New cells per second, minus a penalty for collisions |
| What it has to beat | Nearest frontier, and soonest reachable frontier |

The last row matters most. In simulation, on a floor of 1.8 m, simply counting the time to turn
covered 389 cells instead of 216 (medians of 80 runs each). A learned rule that beats only the
weaker one has shown little. And one that wins in simulation has shown nothing about the real
robot yet.

Needed first: a simulator with obstacles, wheel slip and sensor noise. `simulate.py` has boxes, but
its wheels never slip.

## The data

| Experiment | Leaves behind | Good for |
|---|---|---|
| Odometry | Ticks, heading, tape readings | Averages, spread, finding constants |
| Infrared | Raw value and distance for each surface | Fitting curves, choosing limits |
| Exploration | Positions, goals, commands, covered cells | Comparing rules, use of time |
| Phone against odometry | Two paths with a common clock | Rotations, testing on unused data |
| Obstacles with tags | Pictures, sightings, tape readings | Camera geometry, share found against distance |
| Loop closure (planned) | Tag sightings, tape crosses | Least squares, outliers |
| Bundle adjustment (planned) | Tag corners in pixels, tape distances | Weights, outliers, sparse tables |

One real recording is here: [the exploration
run](https://github.com/cnpcshangbo/wonder_dash/blob/main/data/frontier-run2/README.md), 90
seconds of wheels, phone positions and goals. Before sharing a recording, look at it: video from
the phone shows rooms and people, and logs can hold network and Bluetooth addresses. In a class,
collect no names and no faces, and ask permission before filming.
