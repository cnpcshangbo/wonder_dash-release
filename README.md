# wonder_dash_driver

Driver node for the Wonder Workshop Dash robot. Unofficial, not affiliated with
Wonder Workshop.

- `node.py`: the ROS node, only translation between ROS and the core
- `core.py`: speed limits, watchdog, emergency stop, odometry, closed-loop motions
- `ble.py`: the Bluetooth link, in its own thread
- `fake.py`: a simulated robot that speaks the same packets
- `protocol.py`: encoding and decoding, described in `doc/protocol.md`

Everything except `node.py` works without ROS.
