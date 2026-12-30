^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package wonder_dash_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-30)
------------------
* First version: driver for the Dash robot over Bluetooth LE, and a simulated robot.
* ``cmd_vel``, odometry, IMU, infrared ranges, buttons, joint states, diagnostics, lights and
  sounds, and actions to drive a distance and turn an angle.
* Stops when ``cmd_vel`` pauses, when the robot is lifted, on an emergency stop, and first of
  all after every connection. Sends only stops for 3 s after connecting.
* After an interruption, follows ``cmd_vel`` only once it has sent zero or paused for
  ``pause_time``, 2 s. If the driver itself hangs, that isn't a pause.
* ``wait_for_zero``: follow ``cmd_vel`` only after its first zero. It always applies when the
  launch file starts a crashed driver again.
* Warns when Bluetooth drops: the robot may keep moving until the driver has reconnected.
* Default scales from measurements on one robot. The wheel size rests on a single one.
