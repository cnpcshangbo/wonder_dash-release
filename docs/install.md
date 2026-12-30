---
title: Install
---

# Install

Needs ROS 2 Jazzy on Ubuntu 24.04. Lyrical and Rolling on Ubuntu 26.04 pass the same tests
with the simulated robot, but have never driven a real one. On other systems, use
[a container](#in-a-container).

```bash
mkdir -p ~/dash_ws/src && cd ~/dash_ws/src
git clone https://github.com/cnpcshangbo/wonder_dash.git
cd ..
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

## In a container

This also works next to a ROS installation, and on systems without one. Build the image in
the repository folder, with `docker` or `podman`:

```bash
docker build -t wonder_dash_dev:jazzy docker
```

Start it with Docker on Ubuntu:

```bash
docker run --rm -it --name dash --net=host --security-opt apparmor=unconfined \
  -v /run/dbus:/run/dbus -v "$PWD":/src:ro wonder_dash_dev:jazzy
```

or with Podman on Fedora:

```bash
podman run --rm -it --name dash --net=host --userns=keep-id \
  --security-opt label=disable -e HOME=/tmp \
  -v /run/dbus:/run/dbus -v "$PWD":/src:ro wonder_dash_dev:jazzy
```

Then, inside:

```bash
mkdir -p /tmp/dash_ws/src && cp -r /src /tmp/dash_ws/src/wonder_dash
cd /tmp/dash_ws && colcon build && source install/setup.bash
```

For another terminal, run `docker exec -it dash bash` (or `podman`), then
`source /tmp/dash_ws/install/setup.bash`.

| Trouble | Cause | Remedy, already in the commands above |
|---|---|---|
| "An AppArmor policy prevents this sender…" | Ubuntu keeps containers away from the Bluetooth service | `--security-opt apparmor=unconfined` |
| Permission denied on `/src` or `/run/dbus` on Fedora | SELinux | `--security-opt label=disable`. Do not add `:z` or `:Z` to `/run/dbus`: that relabels a system folder |
| Podman: the Bluetooth service refuses the connection | Podman gives you another user number inside | `--userns=keep-id` |
| Podman cannot find the image `ros:jazzy-ros-base` | It may not look on Docker Hub for short names | The Dockerfile says `docker.io/library/ros:…` |

These options give the container access to the host's network and system services. Use them
only with an image you built yourself.

## Keep robots apart on one network

All ROS 2 programs on a network with the same domain number hear each other, and every robot
here is called `/dash` by default. Someone else's `cmd_vel` would then drive your robot. If
only one computer needs to see the robot, set this in every terminal:

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Otherwise give each robot its own number, for example `export ROS_DOMAIN_ID=7`.

## In a Distrobox

On another Linux distribution, [distrobox.ini](https://github.com/cnpcshangbo/wonder_dash/blob/main/distrobox.ini) makes a Jazzy box that shares your
home directory, so a clone under it works inside the box at the same path. It needs
[Distrobox](https://distrobox.it/) and Podman on the host (Docker is untested). From the root of
the clone:

```bash
distrobox assemble create
distrobox enter wonder-dash-jazzy -- bash docker/test.sh
```

Tested on Fedora 42. Inside the box, bleak can reach the host's Bluetooth service and connect to
a real Dash; run `source /opt/ros/jazzy/setup.bash` before using `ros2` there.

## Tested with

| | |
|---|---|
| ROS 2 Jazzy, Python 3.12, bleak 0.21.1 | All tests except those for finding tags, which need OpenCV |
| ROS 2 Lyrical and Rolling, Python 3.14, bleak 2.1.1 | The same |
| Python 3.12 and 3.13, no ROS, with OpenCV | The parts that need no ROS, and the tests for finding tags |
