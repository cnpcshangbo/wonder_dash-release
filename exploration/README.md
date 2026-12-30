# Exploration program

Dash picks its own way over a small floor, keeps a map of where it has been, and records
everything. A plain Python program, not a ROS 2 node. It uses the driver files of this
repository without ROS.

> [!WARNING]
> **This version has not driven a real robot.** The runs of 2026-12-26 used earlier versions with
> an older copy of the driver, and so did the ones in the
> [videos](../docs/results-exploration.md#the-run-in-the-demo). [Two later
> runs](../docs/results-exploration.md#two-runs-in-the-evening) used newer versions, which aren't
> here yet. Tests show that this one makes the same decisions from the sensor data of the
> published run and sends the same commands. They don't show how a real robot reacts to it.

## Try it without a robot

Needs Python 3.10 or newer, nothing else. In the folder of this repository:

```bash
python3 exploration/explorer.py --floor 1.8 --fake
```

Open <http://127.0.0.1:8770> and press *Prepare*. The robot turns to its start heading. After
about 12 seconds the page says READY; press *Start*. The simulated robot explores for 90 seconds.
The recording is in `runs/`. End the program with Ctrl-C.

The simulated floor has no walls and no obstacles. To compare the two rules below in a room with
walls, 80 runs each, in a few seconds; and the same with three boxes in it:

```bash
python3 exploration/simulate.py
python3 exploration/simulate.py --boxes 3 --floor 2.0
```

## With a robot

1. Read [Safety](../docs/safety.md), also the part about programs that choose their own way.
2. Clear a square of at least 1.8 × 1.8 m and measure it. **Close it off on all sides with
   something solid.** The program also stops the robot 25 cm before the edge of that square, but
   don't rely on that: it goes by the robot's own estimate of where it is, knows nothing about
   narrower parts, and does nothing while Bluetooth is down.
3. `pip install bleak`. Close the official app and the ROS 2 driver: Dash accepts one connection.
4. Put the robot in the middle. An adult stays within reach the whole time:

   ```bash
   python3 exploration/explorer.py --floor 1.8 --prediction 'about 200 cells, 65 s of turning'
   ```

5. *Prepare* connects, waits 3 seconds and turns the robot to its start heading. Mark the start
   with tape. Then *Start*.
6. Afterwards measure where it really is, and write that into `truth.json` in the recording.

If the page says PICK UP THE ROBOT, do it at once. Hold it by the body, not by the wheels. Do the
same if the program or the computer dies while the robot drives: nothing else stops it then, and
nothing starts the program again. Linux may keep the old connection open. If the program cannot
find the robot afterwards, run `bluetoothctl disconnect <address>` first.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--floor` | none, required | Shorter side of the clear floor in metres, 1.8 to 4 |
| `--goals` | `nearest` | How to choose the next goal, see below |
| `--phone` | no phone | Network address of a phone that runs iMuninn. Its position is recorded and drawn, and not used for steering without `--avoid` |
| `--tags` | none | File that describes printed AprilTags. The phone's pictures are searched for them, and they are drawn as obstacles. Needs `--phone` |
| `--avoid` | off | Also drive around obstacles with a tag. Needs `--tags`. Simulation only |
| `--address` | first robot found | Bluetooth address, if there are several robots |
| `--out` | `./runs` | Where to record |
| `--seconds` | 90 | Time limit, at most 300 |
| `--start-heading` | 180 | Direction to turn to before the start, in the robot's own degrees |
| `--prediction` | none | What you expect. Stored before the run begins |
| `--port` | 8770 | Port of the page |
| `--listen` | `127.0.0.1` | Who can open the page. By default only this computer. **`0.0.0.0` lets everyone on your network drive the robot** |

The phone needs the Python package of [iMuninn](https://github.com/Bardreamaster/imuninn), and
`--tags` also OpenCV: `pip install opencv-python-headless 'imuninn[video,mcap]'`.

## The two rules for choosing a goal

| Rule | Takes the frontier cell that is | Tried on |
|---|---|---|
| `nearest` | Nearest | Real runs, with other versions: [Results](../docs/results-exploration.md) |
| `soonest` | Reached soonest, turning included | Simulation only |

The robot turns slowly, so the nearest goal, when it lies behind, can take longer than a farther
one ahead. [Experiment 3](../docs/experiments.md#3-frontier-exploration) compares them.

## Obstacles

| Sensor | What the program does with it |
|---|---|
| Phone camera, `--tags` and `--avoid` | Puts obstacles with a printed tag on the map and drives around them |
| Bump or stall reported by the robot | Ends the run. Always on |
| Infrared | Marks a cell from 60 and turns away from 100. Always on, and only a helper: it sees no farther than about 10 cm, and in the first six recorded runs it never went off. In a later one it did, with a limit of 30, and the robot [got caught all the same](../docs/results-exploration.md#the-run-in-the-demo) |

**An obstacle without a tag is not seen.** [Seeing obstacles](../docs/obstacles.md) explains how
it works, how to print the tags, what has been tested and in which order to try it.

## What ends a run

The time limit, the Stop button, Ctrl-C, or one of these: the robot is lifted, reports a bump,
turns without its wheels, doesn't move although it should, jumps in position, leaves the allowed
area, or sends nothing for half a second; Bluetooth drops; the recording fails. With `--avoid`
also: for one second no picture was searched or no position came from the phone, or the phone
contradicts the wheels. The program then sends stop until the wheels stand still, for up to a
minute. Without Bluetooth, nothing it sends arrives.

## The recording

One folder per run:

| File | Contents |
|---|---|
| `meta.json` | Settings, prediction, start time, checksums of the source |
| `packets.jsonl` | Everything the robot sent, undecoded |
| `commands.jsonl` | Every drive command |
| `decisions.jsonl` | Position, goal and reason, about 20 times a second |
| `events.jsonl` | New goals, returns to old places, tags found or moved, a phone that is no longer believed, and the end: where, why and what the robot was doing |
| `snapshots.jsonl` | The whole map, twice a second |
| `phone_pose.jsonl` | Every position of the phone |
| `tags.jsonl` | With `--tags`: every picture that was searched while driving, and the tags in it. No pictures |
| `tags_found.jsonl`, `seen.json` | From `tags.py find --run`: the same, found afterwards in the phone's video, and the places on the map |
| `summary.json` | Results |
| `truth.json` | For your tape measurements |
| `source/` | The program and driver files that ran |

Bluetooth and network addresses are left out. The packets do contain the level of the robot's
microphone, without any sound, and the times of day are recorded. Think about both before you
share a recording.

To work out the results and draw the map, turn the recording into simpler files first. These have
no microphone level and no times of day, so they are also the better form for sharing:

```bash
python3 exploration/export.py runs/<your run> data/my-run
python3 tools/analyze_exploration.py data/my-run --svg map.svg
```

[data/frontier-run2](../data/frontier-run2/README.md) explains the simpler files. It holds the
real run.

## Good to know

- The speeds are not what they say. The program asks for 0.12 m/s and 0.7 rad/s; the robot
  drove 0.10 and turned 0.4. The earlier driver had a wrong scale for turning. It is kept on
  purpose, so that the robot gets the same commands. With the driver's present scale it would turn
  about twice as fast, which nobody has tried.
- "Covered" is where the robot has been. With `--tags` the page also shows where the camera
  has looked. That doesn't mean free: only something with a tag would have been noticed.
- Nothing corrects the position. It is odometry. There's no loop closure and no SLAM;
  `revisits` counts only what odometry believes.

## Tests

```bash
python3 -m pytest exploration
```

They take about a minute and need no robot. One of them gives the program the sensor data of the
published run and expects the same 18 goals and 1,782 decisions. The tests of `tags.py` are
skipped if OpenCV is missing.

## The files

| File | What it is |
|---|---|
| `explorer.py`, `page.html` | The program and its page |
| `phone_map.py` | Puts phone, tags and the camera's view on the robot's map. Plain geometry |
| `tags.py` | Finds tags in pictures, prints tags |
| `simulate.py` | Many runs in simulated time |
| `export.py` | Turns a recording into simpler files |
