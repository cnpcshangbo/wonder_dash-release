# Topics, services, actions and settings

Names are relative to the launch namespace, `dash` by default.

## Topics

| Topic | Type | Notes |
|---|---|---|
| `cmd_vel` (subscribed) | `geometry_msgs/Twist` | Uses `linear.x` and `angular.z`. `TwistStamped` with `stamped_cmd_vel: true` |
| `odom` | `nav_msgs/Odometry` | From the wheel encoders and the robot's own heading |
| `imu` | `sensor_msgs/Imu` | Gyro and accelerometer, no orientation |
| `range/front_left`, `range/front_right`, `range/rear` | `sensor_msgs/Range` | Infrared, roughly 5 to 20 cm, not calibrated: 5 cm reads as 6.5 and 20 cm as 25. Expect it to depend on colour; not measured. Infinity when nothing is seen |
| `buttons` | `sensor_msgs/Joy` | Main button, then 1, 2, 3 |
| `joint_states` | `sensor_msgs/JointState` | Wheels, head pan and tilt |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Connection, sensor rate, e-stop, status flags |
| `/tf` | | `odom` to `base_link`. Turn off with `publish_tf: false` when fusing |

## Services

| Service | Type | Notes |
|---|---|---|
| `reset_pose` | `std_srvs/Trigger` | Moves the odometry origin to the robot |
| `e_stop` | `std_srvs/SetBool` | `true` stops and refuses all motion until `false` |
| `set_light` | `wonder_dash_msgs/SetLight` | `neck`, `left_ear`, `right_ear`, `tail`, `eye`, or empty for all |
| `play_sound` | `wonder_dash_msgs/PlaySound` | A built-in sound. An unknown name returns the list |

## Actions

| Action | Type | Notes |
|---|---|---|
| `drive_distance` | `wonder_dash_msgs/DriveDistance` | Metres, negative is backward |
| `turn` | `wonder_dash_msgs/Turn` | Radians, counter-clockwise positive |

One goal runs at a time. Any `cmd_vel` message takes over and aborts it.

```bash
ros2 action send_goal /dash/turn wonder_dash_msgs/action/Turn "{angle: 1.57}"
ros2 service call /dash/set_light wonder_dash_msgs/srv/SetLight "{light: neck, color: {r: 1.0}}"
ros2 service call /dash/play_sound wonder_dash_msgs/srv/PlaySound "{sound: hi}"
ros2 service call /dash/e_stop std_srvs/srv/SetBool "{data: true}"
```

## Settings

They are in [dash.yaml](https://github.com/cnpcshangbo/wonder_dash/blob/main/wonder_dash_bringup/config/dash.yaml); pass your own file with
`params_file:=`. `ros2 param describe /dash/dash_driver <name>` explains each one.
