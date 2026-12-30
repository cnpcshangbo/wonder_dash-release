# Architecture

![Dash talks over Bluetooth either to the ROS 2 driver or to the exploration program. The phone's pose is recorded, and printed tags in its picture are put on the map; steering by them is only simulated. Loop closure and fusion are planned.](assets/architecture.svg)

| Package | Contents |
|---|---|
| [`wonder_dash_driver`](https://github.com/cnpcshangbo/wonder_dash/tree/main/wonder_dash_driver) | The driver node, the protocol, the simulated robot |
| [`wonder_dash_msgs`](https://github.com/cnpcshangbo/wonder_dash/tree/main/wonder_dash_msgs) | Services and actions |
| [`wonder_dash_description`](https://github.com/cnpcshangbo/wonder_dash/tree/main/wonder_dash_description) | URDF model, with estimated dimensions |
| [`wonder_dash_bringup`](https://github.com/cnpcshangbo/wonder_dash/tree/main/wonder_dash_bringup) | Launch file and settings |

Three folders sit outside the packages. [`exploration/`](https://github.com/cnpcshangbo/wonder_dash/tree/main/exploration) is the exploration program,
[`data/frontier-run2/`](https://github.com/cnpcshangbo/wonder_dash/tree/main/data/frontier-run2) holds the recording of one run, and [`tools/`](https://github.com/cnpcshangbo/wonder_dash/tree/main/tools)
has the scripts that test the robot and work out the results.

## Still missing

Head movement, an obstacle stop and an RViz launch for the driver are still missing, and we
haven't tested several robots together. If you'd like to report a result or change the code, start
with [Contributing](https://github.com/cnpcshangbo/wonder_dash/blob/main/CONTRIBUTING.md). The [hardware checklist](hardware_checklist.md) says
what still has to be measured.
