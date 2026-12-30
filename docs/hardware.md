# Hardware

Nothing has to be built. Dash comes assembled, and the phone is held on with rubber bands.

| Part | Used here | Needed for |
|---|---|---|
| Wonder Workshop Dash | One robot, unchanged | Everything except the simulator |
| Computer with Bluetooth LE | Fedora; the software also runs on Ubuntu 24.04 | Everything except the simulator |
| Phone | iPhone 13, which has no LiDAR | Phone pose, camera |
| Rubber bands | | Holding the phone |
| Tape measure, painter's tape | | Every experiment that claims a distance |
| Printed AprilTags | Family 36h11, black square 65 mm wide. Six found in a real run | [Seeing obstacles](obstacles.md), steering so far only simulated; loop closure, planned |

Dash measures its wheels, heading, rotation rate, acceleration, reflected infrared (two sensors
in front, one behind), buttons and head angles. It has no camera and no range sensor beyond
about 25 cm. That is what the phone is for.

## Mount the phone

![A phone held sideways against the front of Dash by two rubber bands, screen outward](assets/phone-mount.jpg)

The picture shows our first try, of 2026-12-25, **with the phone the wrong way round**: the screen
faces forward and the camera looks at Dash's head. Copy the place and the rubber bands, but turn the
phone round.

1. Lay the phone sideways against the front of the robot, above the light on its chest. That's
   the side with two infrared windows; the back has one. The rear camera faces forward, away from
   the robot, and the screen faces its head.
2. Hold it with rubber bands. It must not move when you shake the robot gently.
3. Look at the camera picture. Nothing of the robot may cover it. In our first test, mounted as in
   the picture, ARKit missed about 0.4 m of motion. The covered camera is the likely cause, but
   that isn't proven.
4. Drive 0.3 m and turn half round. Check that nothing slipped and that the robot doesn't
   tip.

Good to know:

- Until 2026-12-28 this page said that the phone goes on the back and hangs in front of the rear
  infrared sensor. That was wrong. It sits above the two front sensors. With the phone on and
  nothing nearby, all three range topics said infinity, which means a raw value below 10.
- The position is a little different every time, so measure it again each time you mount it.
- Dash weighs 0.8 kg and many phones 0.2 kg, so it tips over more easily. Keep the phone low
  and near the middle, and start with `max_linear: 0.1`.
- Weight changes how far the robot rolls on after a stop. Measure the distances again.
- Leave the front infrared sensors and the main button free.
- The rubber bands go round the ears, so the phone sits on the head. Don't turn the head in a run.

## Phone app

We used [iMuninn](https://github.com/Bardreamaster/imuninn), a free and open-source app by
others. It sends the phone's pose, motion sensors and video over Wi-Fi. We received about
60 poses a second.

- Keep the app open and the screen on. In the background or locked, it refuses connections.
- Phone and computer must be on the same network. The phone's address can change; find it
  with `imuninn list`.
- `imuninn record -o run.mcap` records everything the phone sends. Do this in every run.
- It has its own ROS 2 package. We haven't tried it with this driver yet.
- **Use a private network.** We saw no password: anyone on the same network may be able to
  watch the camera. Close the app when you are done.

An iPhone without LiDAR gives pose and video, not depth. ARKit's axes point wherever the phone
did when the app started, so the angle to the robot's axes is different in every run and has to
be measured.

## A sturdier holder

Rubber bands are enough to try things out, but the camera position isn't repeatable. The
building brick connectors, an accessory for Dash, take LEGO® Technic parts. Both kinds of hole
were tried with real parts and fit: the cross-shaped ones and the round ones. So a holder needs
no change to the robot: Technic beams on the connectors, and a printed phone clip pinned to the
beams. **It has not been designed or tried yet.**

To use the phone's camera in ROS, measure where it sits and publish that as a static transform
from `base_link`.
