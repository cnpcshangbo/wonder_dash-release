#!/bin/bash
# Build and test all packages in a new workspace. CI runs this too. Locally:
#   docker build -t wonder_dash_dev:jazzy docker
#   docker run --rm --init -v "$PWD":/src:ro wonder_dash_dev:jazzy /src/docker/test.sh
set -eo pipefail
repository=$(realpath "$(dirname "$0")/..")
workspace=$(mktemp -d)
source "/opt/ros/$ROS_DISTRO/setup.bash"
# Two containers on one Docker network would hear each other's robots.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir "$workspace/src"
cp -r "$repository" "$workspace/src/wonder_dash"
cd "$workspace"
(cd src/wonder_dash && ament_flake8 tools exploration) || failed=1
(cd src/wonder_dash &&
  PYTHONPATH=wonder_dash_driver python3 -m pytest -q tools exploration) || failed=1
colcon build --event-handlers console_direct+
source install/setup.bash
colcon test --return-code-on-test-failure --event-handlers console_direct+ || failed=1
colcon test-result --verbose
exit "${failed:-0}"
