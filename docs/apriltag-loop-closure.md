# AprilTag loop closure: a design

**Status: planned.** Finding tags while the real robot drives has worked, with a newer version of
the program than the one here and another detector, pupil-apriltags. But nothing recognises a
place yet or corrects the path. A run of 300 s shows what there is to correct: in the phone's own
map four tags ended up 9 to 13 cm from where they had been before the start
([details](results-exploration.md#two-runs-in-the-evening)). Nothing has been measured with a
tape. The same tags first serve another purpose, [seeing obstacles](obstacles.md). Numbers about
our robot come from [its exploration runs](results-exploration.md); limits marked *proposal* are
where we would start.

## What it should do

Odometry adds up small errors and never notices. When the robot sees the same printed marker a
second time, it can compare where it *thinks* the marker is now with where it thought it was
before. The difference is the error collected in between, and it can be spread back over the path.
That is a loop closure.

```text
start ──► sees tag 3 ──► drives on, error grows ──► sees tag 3 again
              ▲                                          │
              └──── same tag, so these two must fit ◄────┘
```

An [AprilTag](https://github.com/AprilRobotics/apriltag) is a black-and-white square with a number
in it. From one picture, with known tag size and camera, software works out where the tag is
relative to the camera.

Why start with tags and not with recognising the room itself: a tag has a number, so there is
little doubt about *which* place it is. That leaves one problem to solve at a time.

## Will it help at all?

Honestly: on our small floor, perhaps not measurably.

| Source of position | Error after a 2.2 m path | Can a tag improve it? |
|---|---|---|
| Robot's own position | Unknown. The phone disagreed by 2 to 4 cm (median) | Perhaps not: a tag is only good to a centimetre or so itself |
| Encoder ticks only | 7 to 19 cm from the robot's own position, depending on the track width | Yes, if it works at all |

So the first test corrects the ticks-only path, where the error is large enough to see. If
that fails, there's no point in trying the harder case. After that: longer paths and a larger
floor.

## Tags on the floor plan

- Family 36h11: widely used and supported by the detector we want to use.
- Number: four to six, all different, upright on walls or boxes around the floor, at the
  height of the phone's camera.
- Fixed firmly. A tag that moves is worse than none.
- Size: a tag of side *s* at distance *d* is about *f · s ÷ d* pixels wide, with *f* the
  camera's focal length in pixels. Examples for a picture with f = 1000; read yours from the
  recording:

| Tag side | at 0.5 m | at 1 m | at 2 m |
|---|---|---|---|
| 5 cm | 100 pixels | 50 | 25 |
| 10 cm | 200 pixels | 100 | 50 |
| 16 cm | 320 pixels | 160 | 80 |

Start with 10 cm and find out in stage 1 how small is too small.

Then there's blur. In our run the robot turned at 0.4 rad/s. With an exposure of 1/60 s and f =
1000 the picture smears by 0.4 × 1000 ÷ 60 ≈ 7 pixels. One small square of a 10 cm tag at 2 m is
only about 6 pixels wide, so the pattern is lost. In drawn pictures a tag was found reliably as
long as the smear was at most half a small square. For our robot and a 10 cm tag that means: up to
0.9 m while turning at 1/60 s. While standing, a tag of 40 pixels is found up to 2.5 m with f =
1000 and up to 3.8 m with f = 1500. Our phone reports about 1,525 pixels. Good light
shortens the exposure and helps. [The rule](obstacles.md#what-the-map-shows).

## From the phone's picture to the robot's position

Four places matter, each with its own axes:

| Frame | What it is | How we get it |
|---|---|---|
| `map` | Corrected world | Result of the loop closure |
| `odom` | Where odometry thinks it started | The driver |
| `base_link` | The robot | `odom` to `base_link`, from the driver |
| `phone_camera` | The camera | Found again in every run, while driving |

The correction moves `odom` inside `map`, and leaves the driver's own output alone. That is the
usual arrangement in ROS ([REP 105](https://www.ros.org/reps/rep-0105.html)), so nothing that uses
`odom` jumps.

You can find where the camera sits without a ruler, from the phone's own position:

- Turning on the spot moves the phone on a circle. Its radius is the distance from the robot's
  turning point, and the direction to its centre gives the side.
- Driving straight shows the angle between the direction of travel and the direction in which
  the camera points, its yaw.

[`phone_map.py`](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/phone_map.py)
finds both while the robot explores, together with the angle between the phone's world and the
robot's map: one least-squares fit over all readings so far. In six recorded runs the phone sat
within 2 cm of the turning point, and its camera pointed between 0.5° to the right and 4.4° to the
left. Ignoring 4.4° would put a tag at 1 m distance 8 cm off, as much as the error we want to
correct.

## The software

Planned as a separate ROS 2 package, so that the driver stays small.

```text
phone app ──► video, camera data ──► decode, undistort ──► AprilTag detector ──► tag sightings ─┐
                                                                                                ▼
Dash driver ──► /dash/odom ─────────────────────────────────────────────────────────► path correction
                                                                                                │
                                                                                                ▼
                                                                                          map → odom
```

- Detector: [`tags.py`](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/tags.py)
  finds tags with OpenCV, without ROS, in recordings and live. It is enough for stages 1 to 3. For
  ROS 2 there is [apriltag_ros](https://github.com/christianrauch/apriltag_ros). It wants an
  undistorted picture (`image_rect`) with `camera_info`, and publishes `detections` and
  transforms.
- Video: [iMuninn](https://github.com/Bardreamaster/imuninn) sends compressed video, with the
  camera's data for each picture. It has its own ROS 2 package, which we haven't tried.
- Decoding can shift the time. Many video decoders work on several pictures at once and hand
  each one out late. On our computer it was 16 pictures, half a second at 30 a second, which is
  more than 10° while turning. `tags.py` uses a decoder that doesn't wait, and carries each
  picture's own time through it.
- Time: every picture carries the phone's clock, and so does the phone's pose. To say where
  the *robot* was, the clock has to be matched to the robot's: 0.1 s of error while turning at 0.4
  rad/s is 2.3°.

For the correction, the path becomes a chain of positions (x, y, heading), a new one every 10 cm or
15°. Neighbours are linked by odometry; each sighting links a position to a tag. Least squares
finds the positions that fit all links best. This is a small *pose graph*
([tutorial](https://doi.org/10.1109/MITS.2010.939925)); a few hundred positions are few enough for
students to write the solver themselves.

- Use the tag's direction and distance, not its tilt. From one picture of a small, flat tag
  the tilt can be ambiguous.
- Give wrong sightings little power: a robust cost function, and the test below.

Accept a sighting only if (*proposals*): no bits had to be corrected; the detector's decision
margin is above a limit found in stage 1; the picture smears by less than half a small square; the
tag is at least 40 pixels wide; at least three pictures in a row agree.

## What gets recorded

Two different events, because coming close to an old place *according to odometry* proves nothing:
a robot that has drifted reports that too.

| Event | When |
|---|---|
| `revisit` | Odometry says it is within 0.15 m of a place it was at least 20 s and 1 m of path earlier |
| `loop_closure` | A sighting of the same tag confirms it. Only this one counts |

```json
[
  {"type": "revisit", "t": 131.4, "t_old": 62.0, "path_between_m": 5.1, "odom_gap_m": 0.11},
  {"type": "loop_closure", "t": 131.4, "t_old": 62.0, "tag": 3, "pictures": 6,
   "correction_m": 0.08, "correction_deg": 4.1, "accepted": true}
]
```

*Invented values, to show the format.* Rejected closures are recorded too, with the reason.

## Stages

Each stage has to pass before the next begins.

| Stage | What | Passes when (*proposal*) |
|---|---|---|
| 0. Simulate | Invented tag sightings with noise, added to a simulated path. Then also wrong ones | It recovers a known error, and one wrong sighting in twenty doesn't make it worse |
| 1. Stand still | Robot and phone in front of a tag at 0.3, 0.5, 1 and 2 m; tape | Distance within 2 cm up to 1 m. Gives the smallest usable size |
| 2. Record only | Drive a loop past the tags. Nothing is corrected | Each tag seen at least twice, with at least 1 m of path between |
| 3. Correct afterwards | Same recordings, on the computer | See the test below |
| 4. Correct while driving | `map` to `odom` published; the robot still steers by `odom` | Same result as stage 3 on the same recording |
| 5. Go back on purpose | The robot decides when to return to a tag | Smaller error than without it, for the same driving time |

Stage 5 is where it becomes *active* SLAM. It is needed: in four runs of 90 s the robot came back
to an earlier place twice, by chance, because exploring rewards new floor only. A simple first
rule: return to the nearest known tag after a fixed distance without seeing one.

## The test that decides

1. Put five tape crosses on the floor and measure them. The program never gets these
   measurements.
2. Drive over them in at least three runs, at least 5 m each. A fixed camera records when the
   robot is on a cross.
3. Compare the error at the crosses with and without correction, for the ticks-only path first.
4. Keep one tag out of the correction. After correcting, does it appear in the same place from
   both sightings?

It works (*proposal*) if the median error at the crosses is at least halved, in all three runs. It
doesn't work if the error isn't smaller in two of three. Anything else is no verdict, and means
more runs.

A tidier-looking map isn't evidence.

## What can go wrong

| Problem | How we would notice | What to do |
|---|---|---|
| Phone slips in its rubber bands | Camera position differs before and after the run | Measure it at both ends; reject the run |
| Tag moved, or number used twice | Large corrections that contradict each other | Fix the tags, use each number once |
| Tilt of the tag flips between two answers | Position jumps between pictures | Use direction and distance only |
| Robot's head hides the tag | Few sightings on one side | Check the picture first |
| Clocks don't match | Errors grow with turning speed | Match them with a quick turn |
| Wrong tag size typed in | All distances wrong by the same factor | Stage 1 |
| Correction looks good, real error doesn't shrink | Tape crosses | Believe the crosses |

## What it would not be

Even if all stages pass, this is SLAM with printed markers on a flat floor. It would not show loop
closure in an unprepared room, a 3D map or [bundle
adjustment](learning.md#bundle-adjustment).

## References

- E. Olson, "AprilTag: A robust and flexible visual fiducial system", *ICRA*, 2011, pp. 3400–3407.
  [doi:10.1109/ICRA.2011.5979561](https://doi.org/10.1109/ICRA.2011.5979561)
- J. Wang and E. Olson, "AprilTag 2: Efficient and robust fiducial detection", *IROS*, 2016, pp.
  4193–4198. [doi:10.1109/IROS.2016.7759617](https://doi.org/10.1109/IROS.2016.7759617)
- G. Grisetti, R. Kümmerle, C. Stachniss and W. Burgard, "A Tutorial on Graph-Based SLAM", *IEEE
  Intelligent Transportation Systems Magazine* 2(4), 2010, pp. 31–43.
  [doi:10.1109/MITS.2010.939925](https://doi.org/10.1109/MITS.2010.939925)
