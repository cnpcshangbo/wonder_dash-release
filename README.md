<p align="center">
  <img src="docs/assets/banner.png" width="100%"
       alt="A Dash robot with a phone held on by rubber bands, next to the map it explored">
</p>

# wonder_dash

Drive a Wonder Workshop Dash robot from ROS 2. Strap a phone to it with rubber bands, and you can
teach and test odometry, mapping and exploration with the pair. There's nothing to build.

**Documentation: <https://cnpcshangbo.github.io/wonder_dash/>** — results, experiments, course
and research notes live there, so this README stays short.

[Demo](#demo) · [What works](#what-works-today) · [Quickstart](#quickstart) ·
[Results](docs/results.md) · [Safety](docs/safety.md) · [Cite](#cite)

> [!NOTE]
> This project is unofficial. It isn't affiliated with, endorsed by or supported by Wonder Workshop.
> The manufacturer doesn't document the robot's protocol. Other open-source projects worked it out,
> and [NOTICE](NOTICE) credits them.

> [!WARNING]
> **If the program crashes or Bluetooth drops while Dash moves, expect it to keep moving.** Stay
> within reach, keep it away from stairs and table edges, and be ready to pick it up. Read
> [Safety](docs/safety.md) before the first drive.

## Demo

<p align="center">
  <img src="docs/assets/demo-exploration.gif" width="800"
       alt="Dash exploring a floor by itself, filmed by a fixed camera, next to its growing map. At
       the end a red obstacle appears on the map, and Dash stops at the foot of a stand.">
</p>

A real run from 2026-12-27, at 8 times real speed and 2 times for the end. Dash picks its own way
and always drives to the nearest edge of the floor it hasn't covered. After 1 minute 32 seconds
its front infrared sensors see the foot of a stand, which is where the red cells come from. It
backs away by only 1 to 2 cm, turns beside the stand, gets caught, reports a bump and stops by
itself. The run lasted 103 seconds and covered 177 cells, or 0.44 m². An earlier version of the
program drove here, not the one in this repository.
[More about this run](docs/results-exploration.md#the-run-in-the-demo), and
[the same day in three views](docs/results-exploration.md#the-run-in-three-views).

## What works today

| | State |
|---|---|
| Drive, sensors, lights and sounds through ROS 2 | Works. The present driver has made [six short moves](docs/results-driver.md#the-present-driver) with one real Dash, on 2026-12-28: straight on, left and right, about 3 seconds each, and it stopped by itself every time. Lights, sounds and driving a given distance have only been tried on the robot with an older version |
| Simulated robot | Works, and needs neither Bluetooth nor a robot. It lives on an empty floor, with no obstacles and no phone |
| Odometry | Works, with a wheel size that comes from a single measurement |
| Frontier exploration | Real runs of up to [300 s](docs/results-exploration.md#two-runs-in-the-evening), all with other versions; the one here hasn't driven a real robot yet. It's a separate Python program in [`exploration/`](exploration), not a ROS 2 node |
| Finding printed tags with the phone's camera | Worked in a real run, with a newer version than the one here: six [tags](docs/obstacles.md) found while Dash drove, from up to 2.7 m away. Nobody has measured yet whether their places on the map are right |
| Steering around obstacles | Only simulated. Every obstacle needs a printed tag on each side; one without a tag goes unseen, except by infrared at the last few centimetres, and not always then |
| Phone pose from ARKit | Recorded, compared with the odometry afterwards, and used to put tags on the map. It isn't fused |
| Loop closure, sensor fusion, bundle adjustment, 3D map | Planned |

**So this is not a SLAM system yet.** The map rests on odometry alone, and nothing corrects its
drift. The numbers behind this table are in [Measured results](docs/results.md).

You need one Dash, a computer with Bluetooth LE, and, for pose and camera, a phone held sideways
on its front with rubber bands. Nothing has to be assembled, soldered or printed.
[Hardware](docs/hardware.md) explains the mounting and which app to use.

## Quickstart

### Without a robot

All you need is Git, and Docker or Podman:

```bash
git clone https://github.com/cnpcshangbo/wonder_dash.git && cd wonder_dash
docker build -t wonder_dash_dev:jazzy docker
docker run --rm -it --name dash -v "$PWD":/src:ro wonder_dash_dev:jazzy
```

If Podman on Fedora says "Permission denied" for `/src`, add `--security-opt label=disable` to the
last command. Inside the container, build and start the simulated robot:

```bash
mkdir -p /tmp/dash_ws/src && cp -r /src /tmp/dash_ws/src/wonder_dash
cd /tmp/dash_ws && colcon build && source install/setup.bash
ros2 launch wonder_dash_bringup dash.launch.py backend:=fake
```

In a second terminal, drive half a metre and ask where the robot is:

```bash
docker exec -it dash bash
source /tmp/dash_ws/install/setup.bash
ros2 action send_goal --feedback /dash/drive_distance \
  wonder_dash_msgs/action/DriveDistance "{distance: 0.5}"
ros2 topic echo /dash/odom --once --field pose.pose.position
```

`x` should now be about 0.5.

To watch the simulated robot explore, plain Python 3.10 or newer is enough, no ROS:

```bash
python3 exploration/explorer.py --floor 1.8 --fake
```

Open <http://127.0.0.1:8770>, press *Prepare*, wait until it says READY, then press *Start*. The
[exploration program](exploration/README.md) has its own page with all the options.

### With a robot

1. Read [Safety](docs/safety.md). Clear the floor and close it off.
2. [Install](docs/install.md) on Ubuntu 24.04, or start the container with access to Bluetooth.
3. Close the official app, because Dash accepts only one connection at a time.
4. Start the driver. It connects to the first Dash it finds and prints its address:

   ```bash
   ros2 launch wonder_dash_bringup dash.launch.py
   ```

   From then on add `address:=AA:BB:CC:DD:EE:FF` with that address. It picks the right robot, and
   without it the driver can't stop the robot after a crash.
5. Drive from the keyboard, in a second terminal. Hold the key down; the robot stops half a second
   after you let go:

   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
     -r cmd_vel:=/dash/cmd_vel -p speed:=0.1 -p turn:=0.5
   ```

[Interfaces](docs/interfaces.md) lists every topic, service, action and setting.

## Documentation

Everything else is on the [documentation site](https://cnpcshangbo.github.io/wonder_dash/), and
in [`docs/`](docs) here:

| | |
|---|---|
| [Measured results](docs/results.md) | The numbers, and how sure we are of each |
| [Experiments](docs/experiments.md) | Step-by-step experiments: odometry, infrared, exploration, phone against odometry, obstacles |
| [Course](docs/course.md) | A route in ten modules, with what is ready and what is not |
| [Seeing obstacles](docs/obstacles.md) | How the phone's camera finds tagged obstacles, and why infrared is not enough |
| [Architecture](docs/architecture.md) | The packages and the folders outside them |
| [Research directions](docs/research-directions.md) | Open questions this platform could help with |
| [Exploration dataset](datasets/dash-exploration/README.md) | 33 real runs, most with pre-run predictions, CC BY 4.0. Three of them (plus one later run) also have dual-view video on [Hugging Face](https://huggingface.co/datasets/cnpcshangbo/dash-exploration-video) and [Zenodo](https://doi.org/10.5281/zenodo.25737084) |

## Data quality gates

We are adding three data quality gates for the runs we publish, so a later
training set can say which runs were checked and how. Completeness asks
whether the logs, timestamps and, where video is claimed, the video for a
run are all there. Consistency asks whether the sensors agree with each
other in space and time, for example how far the phone pose sits from the
wheel odometry (`phone_gap_m`). Predictive consistency asks whether a
prediction was written before the run and whether the outcome landed
inside the interval it stated.

The current definitions are **gate v0**, dated 2026-12-29, and they live in
the [dataset README](datasets/dash-exploration/README.md#data-quality-gates).
Gate v0 is definitions only. No run in the current dataset has a formal
pass or fail verdict yet, and no model we have published was filtered by
these gates. Gate v1 will be the first version with frozen numeric
thresholds and a verdict recorded for each run. Changes to a definition or a threshold
get dated entries in that same dataset section, and older verdicts keep the
version label they were judged under.

We also plan to test whether the gates improve training: train the same
recipe on runs that pass the gates and on a same-sized set drawn without
regard to gate status, then drive both policies on the real robot. That comparison hasn't been run. Until it has, treat the
gates as bookkeeping that makes later tests possible, not as a proven filter.

## Develop

```bash
docker run --rm --init -v "$PWD":/src:ro wonder_dash_dev:jazzy /src/docker/test.sh
```

This builds everything and runs the tests with the simulated robot, the same way the continuous
integration does. On another Linux distribution, [distrobox.ini](distrobox.ini) makes a Jazzy box
that shares your home directory. [Contributing](CONTRIBUTING.md) says how to report a result or
change the code, and the [hardware checklist](docs/hardware_checklist.md) says what still has to
be measured.

## Cite

There's no paper. To cite the software, use *Cite this repository* on GitHub, which reads
[CITATION.cff](CITATION.cff).

## License and credits

Copyright 2026 Bo Shang. Apache-2.0, see [LICENSE](LICENSE). [NOTICE](NOTICE) names the projects
whose work on the protocol made this possible.

Most of the code and documentation was written with an AI assistant, Anthropic's Claude, under the
direction of Bo Shang.

LEGO® is a trademark of the LEGO Group of companies, which does not sponsor, authorize or
endorse this project.
