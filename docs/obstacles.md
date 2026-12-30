# Seeing obstacles

**Status: finding tags works on the real robot. Steering around them is only simulated.** In a
[run of 300 s](results-exploration.md#two-runs-in-the-evening) on 2026-12-27 a newer version of the
program than the one here found six tags while Dash drove, and put them on the map. Nobody has
measured with a tape whether they're in the right place. No real robot has avoided anything with a
tag yet. The robot's infrared sensors have been tried in all our runs, and they are not enough.

The clip shows a tag from close up while the robot stands still, at about six times real speed. Our
program reads the tag in every frame.

![A printed tag close up, seen by the phone on the standing robot](assets/demo-phone-onboard.gif)

## Three sensors, three jobs

| Sensor | Sees | Does not see | Job |
|---|---|---|---|
| Phone camera with [AprilTags](https://github.com/AprilRobotics/apriltag) | A printed tag, and where it stands. In drawn pictures up to 0.9 m while turning and farther when standing. In a real run up to 2.7 m, with black squares of 65 mm | Anything without a tag | Main sensor. Puts obstacles on the map before the robot is near them |
| Bump and stall report of the robot | That it touched something or got stuck | Where it was touched. Soft touches, perhaps | Fallback. Ends the run |
| Infrared, two in front | Something light-coloured, closer than about 10 cm | Dark, thin or slanted things; anything farther away | Helper only. Turns the robot away at the last moment |

## Why not infrared

The sensor measures how much of its own light comes back. That depends on the distance, but as
much on the colour and the angle of the surface.

| Run of 2026-12-26 | Limit for marking an obstacle | Highest front reading | Obstacles marked |
|---|---|---|---|
| The [published run](results-exploration.md) | 60 | 48 | None |
| Three later ones | 60 | 2, 4 and 1 | None |
| Two later ones | 30 | 4 and 7 | None |

In the later runs there were obstacles on the floor. None was marked and none avoided, also after
the limit had been halved. This doesn't prove that infrared failed to see them: nobody wrote
down where they stood. By our rough calibration 30 means about 12 cm, and the robot may never have
been that close to one. The sensors did work: the rear one went up to 255 in one of these runs.

On 2026-12-27, with the limit at 30, infrared did mark something: the foot of a stand. It didn't
help much. Dash backed away by 1 to 2 cm, turned beside the stand and got caught. The demo
[video](results-exploration.md#the-run-in-the-demo) shows it. In a later run Dash drove straight
into the side of a printer. Front infrared never read more than 19 of 255 in the last seconds, with
the limit at 30. The printer had a tag, but only on its front.

Either way the conclusion is the same. A sensor that must be within a hand's width of a light
surface can't be what a robot plans with. [Experiment 2](experiments.md#2-infrared-and-obstacles)
measures how far it really sees.

## What the map shows

| On the page | Means | Does not mean |
|---|---|---|
| Green | The robot's body has been there | |
| Blue-grey | The camera has looked there. A tag standing there would have been found | That it is free. A box without a tag is still invisible |
| Orange circle | A tag was seen there in at least three pictures that agree. The circle is as large as you said the obstacle is | |
| Red | Infrared was above its limit | |

A place counts as looked at if it was

- inside the picture, less 4 degrees at each side,
- not behind a known obstacle,
- close enough for a tag to be at least 40 pixels wide, and
- close enough for the speed at which the robot was turning.

The last point matters most. While the robot turns, the picture smears. We drew tags at distances
of 0.4 to 1.5 m and slants up to 45° and smeared them. As long as the smear was at most half of
one of the eight squares across a tag, 97 to 100% were found; at 0.8 of a square, 25 to 40%. So:

*farthest distance = 0.06 × size of the tag ÷ (turning speed × exposure time)*

| Tag of 10 cm, exposure 1/60 s, f = 1500 pixels | Standing | 0.2 rad/s | 0.4 rad/s, our robot | 0.7 rad/s |
|---|---|---|---|---|
| Counts as looked at up to | 3.8 m | 1.8 m | 0.9 m | 0.5 m |

*f* is the focal length of the camera. It decides only the distance while standing: with f = 1000
that is 2.5 m. While turning it cancels out. With twice the light the exposure is half as long,
and the distances while turning double. Both assumptions were close in the run of 300 s: our
iPhone reported 1,521 to 1,553 pixels, for pictures 1,920 pixels wide, and 1/60 s. In the next run
it came close to a bright obstacle, and there it went up to 1,615 pixels and down to 1/108 s. The
program takes the focal length from each picture, but always assumes 1/60 s.

## How a tag gets onto the robot's map

Phone and robot have different axes, and they lie differently in every run: ARKit's world starts
where the phone pointed when its app started.

```text
picture ──► tag, seen from the camera ──┐
                                        ├──► tag in the phone's world ──► tag on the robot's map
phone's pose at the same moment ────────┘                                       ▲
phone's track + robot's track ──► least squares ──► angle, offset, mounting ────┘
```

1. Picture and pose carry the same clock, the phone's. So a delay in the network doesn't
   shift a tag in the phone's world. It does matter for the fit below, which compares the phone
   with the newest position of the robot: in our runs the robot's packets came about 0.05 s late,
   5 mm of driving.
2. The tag is remembered in the phone's world. When the fit gets better, all tags on the map
   get better with it.
3. The fit looks for the angle and offset between the two worlds and for the place of the
   phone on the robot, so that both tracks agree. At the start the robot hasn't driven yet and
   the angle can't be seen. Then the program assumes that the camera points straight ahead, give
   or take 6 degrees.
4. A phone that contradicts the wheels by more than 12 cm for more than 2 seconds isn't
   believed any more. The obstacles stay where they were, and new ones are not added. With
   `--avoid` this ends the run.

We replayed the six recorded runs, giving the fit one reading after the other:

| Fit from | Distance between phone and wheels in the rest of the run, median of each run | At most |
|---|---|---|
| Nothing but the direction of the camera | 2 to 8 cm | 12 cm |
| The first 15 s | 1 to 8 cm | 10 cm |
| The first 30 s | 1 to 5 cm | 11 cm |

The program goes on fitting to the end. Then each new reading was 1 to 2 cm away from the fit in
the middle of a run, and 7.7 cm at most. For that the program leaves room: it keeps 18 cm between
the robot's middle and the circle, about 9 cm for half the robot and 9 cm for errors. An error
of the tag itself comes on top, and it hasn't been measured. Give obstacles a generous radius.

## Driving around obstacles

With `--avoid` a goal is only accepted if the robot can get there and keep its distance, around
corners if necessary. If a tag turns up on the way, the robot chooses again. Without `--avoid`
tags are only drawn.

**With `--avoid` the robot does not drive without the camera.** It would not notice any obstacle
then. So it stands still after *Prepare* until pictures are being searched, for at most 20
seconds. And the run ends if for one second no picture has been searched, no position has come
from the phone, or its tracking wasn't normal; or if the phone is no longer believed. The robot
drives about 10 cm in that second. In our six runs the longest gap between two positions of the
phone was 0.8 s, and in a later one, on a busy network, 4 s. So a run may end now and then without
need.

In a simulated room of 2 × 2 m, with boxes that infrared doesn't see and tags on all four sides,
80 runs of 90 s each:

| Boxes, rule | Runs that touched a box, without `--avoid` | With `--avoid` | Cells covered with `--avoid` |
|---|---|---|---|
| 1, nearest | 22 of 80 | 0 | 188 to 322 |
| 3, nearest | 46 | 0 | 183 to 304 |
| 5, nearest | 63 | 0 | 88 to 291 |
| 3, soonest | 64 | 0 | 225 to 485 |

`python3 exploration/simulate.py --boxes 3 --floor 2.0` repeats a line in a few seconds. Zero is
the simulation's answer, not the robot's. Its boxes have tags on every side, its wheels don't
slip, and its phone is never more than a few centimetres wrong.

The whole chain has been tried once with drawn video: two simulated runs of 30 s, drawn as the
phone would see them, compressed as H.264, stored in iMuninn's format and searched. All ten tags
that were found stood within 0.5 cm of their true place. The odometry had no error in that test,
so this only shows that clocks, axes and lens are handled correctly.

## Try it

You need `pip install opencv-python-headless`, and for the phone `pip install
'imuninn[video,mcap]'`.

```bash
python3 exploration/tags.py print 1-8 --size 0.10 tags.html
```

Open the page, print it at 100% and measure the black square. Glue the tags upright on boxes, on
every side from which the robot can come, at the height of the camera. Then describe them in
`tags.json`: the measured side of the black square, and how far the obstacle reaches from the tag,
both in metres.

```json
{"1": {"size_m": 0.10, "radius_m": 0.12}, "2": {"size_m": 0.10, "radius_m": 0.12}}
```

Search a recording of the phone afterwards, together with the recording of the robot:

```bash
imuninn record -o phone.mcap                   # in a second terminal, during the run
python3 exploration/tags.py find phone.mcap --tags tags.json --picture view.png \
  --run runs/<your run>
```

Look at `view.png` first. **Videos show rooms and people. Keep them private.**

## The order of tests

One change for each run, and the next only after the one before it has passed. The limits are
proposals.

| Stage | What is new | Passes when |
|---|---|---|
| 1. Look | Nothing in the program. Tags on the obstacles, phone video recorded, tags searched afterwards | The robot's head leaves the picture free. Each tag is found where the tape says, within 5 cm |
| 2. Draw | `--tags`: found while driving, still not used for steering. The phone's video is recorded too | Same tags and places as `tags.py find` gives for the video: compare `tags.jsonl` with `tags_found.jsonl`. No more gaps in the robot's packets than before |
| 3. Avoid | `--avoid` | Five runs among at least three boxes without touching one |

For all stages: write down where every obstacle stands, with a tape, before the run. Without
that, a run says nothing about any sensor. The [safety rules](safety.md) stay the same: tags don't
see feet, pets or stairs.

## What it cannot do

- Find anything without a tag. That needs depth from the camera or a depth sensor.
- Tell where a bump came from. So no obstacle is marked for it, and the run ends.
- Notice an obstacle that is moved away. The circle stays.
- Correct the robot's position. Seeing the same tag again could do that: [AprilTag loop
  closure](apriltag-loop-closure.md), which is still a plan. This isn't SLAM.
