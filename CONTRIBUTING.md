# Contributing

Reports from other robots are the most useful contribution right now. Everything here was
measured on a single Dash.

## Report a result

Open an issue with:

- what you ran, with the exact command and the version of this repository
- robot and roughly how old it is, computer, ROS 2 version, floor
- how you measured: tape, camera, or the robot's own odometry. Say which. The driver stops by
  its own odometry, so its own number cannot show that it was right
- how many runs, and all of them, including the bad ones
- a recording from `ros2 bag record -a`, if you can share it

**Check recordings before you share them.** Videos can show homes, faces and children, and logs
can contain Bluetooth and network addresses.

The [hardware checklist](docs/hardware_checklist.md) lists what is still open.

## Change the code

```bash
docker build -t wonder_dash_dev:jazzy docker
docker run --rm --init -v "$PWD":/src:ro wonder_dash_dev:jazzy /src/docker/test.sh
```

If Podman on Fedora says "Permission denied" for `/src`, add `--security-opt label=disable` to the
`docker run` command.

This builds everything and runs the tests with the simulated robot. The tests for finding tags need
OpenCV and are skipped there. The continuous integration does the same on ROS 2 Jazzy, Lyrical and
Rolling, and runs the tag tests separately.

- Passing tests show that the code agrees with our description of the protocol. They do not
  show that a real robot behaves that way. Say in the pull request whether you tried one.
- Anything that can move the robot needs a test for how it stops.
- New facts about the protocol go into
  [protocol.md](wonder_dash_driver/doc/protocol.md) with their source.
- Describe what works, what was tried once and what is planned as three different things.

Contributions are under the license of this repository.
