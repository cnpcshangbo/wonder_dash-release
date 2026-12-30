# Pictures and videos

What each file must show, for whoever makes it. **Keep the file names: the README and the
documents link to them.** A file that still says `WONDER_DASH_PLACEHOLDER` hasn't been made yet.

| File | Shows | Size | Status |
|---|---|---|---|
| `banner.png` | Robot with phone, next to its map | 1600 × 500, under 500 kB | Done. Photo of 2026-12-25 with the phone the wrong way round, map of 2026-12-26 |
| `phone-mount.jpg` | The phone in its rubber bands, still the wrong way round | 800 × 500 | 2026-12-25. To be replaced |
| `demo-exploration.gif` | An exploration run: fixed camera on the left, map on the right | 800 × 450, 22 s, under 5 MB | Done, from the run of 2026-12-27 |
| `demo-three-views.gif` | An exploration run: fixed camera, phone on the robot, map | 800 × 500, 18 s, under 5 MB | Done, from the first half of another run of 2026-12-27 |
| `demo-phone-onboard.gif` | The phone's view of a printed tag, close up | 480 × 360, 10 s, 2 MB | Done |
| `demo-replay.gif` | The map growing, with both paths. In [the results](../results-exploration.md#the-run-in-the-replay), not in the README | 480 wide, 10 to 17 s, under 5 MB | Done, from the recording of the run at 19:28 on 2026-12-26 |
| `map-run2.png` | Finished map of the run | 1280 × 1472 | Done, from the recording |
| `architecture.svg` | Parts and connections, with planned ones marked | About 1200 wide | Done |

Larger videos stay out of git. Attach `demo-exploration.mp4`, `demo-three-views.mp4`,
`demo-phone-onboard.mp4` and `demo-replay.mp4` to a release: H.264, 1280 × 720 or larger, no
sound. There is no release yet.

## Before any file goes in

- [ ] People: nobody recognisable. No children, not even from behind, without the parents'
      permission.
- [ ] Home: no letters, photos, addresses, screens or views from a window.
- [ ] Sound removed. Conversations are easy to miss.
- [ ] Data about the file removed: place, device and names. `exiftool -all= picture.png`, and
      `-map_metadata -1` for ffmpeg.
- [ ] Watched to the end by someone who didn't make it.
- [ ] Honest: real speed, or the speed-up is written in the picture. No cut hides a failure. A
      simulation says "simulation".
- [ ] No logo of the robot's maker added, and nothing that looks like an official product.
- [ ] Text description in the README matches what is really to be seen.

## Banner

- Left half: photo of Dash with the phone held on by rubber bands, from the side and slightly
  above, on an empty floor. The rubber bands must be visible, because they are the point.
- Right half: the map from `map-run2.png`, without its caption.
- Its own plain background, so that it works in light and dark mode. Nothing important in the
  outer 5%.
- Text: only `wonder_dash`. No "SLAM", since the project doesn't do that yet.

## Exploration run

- Left: the picture of a camera on a stand that doesn't move. Right: the map, drawn from the
  recording and lined up with the video by the motion of the wheels.
- The run is in one piece, from the start until after the stop. It shows the bump at the end, and a
  video that replaces it mustn't cut such a thing out either.
- Written in the picture: `Real run`, the date, the speed, the time since the start, `path by phone,
  turned to fit` and `Phone position: recorded, not used for steering`.
- The red cells come from infrared, and the picture says so. Don't write that Dash avoids obstacles.
- Clothes, bags and a toy can be seen behind the robot. That was looked at and
  accepted before the video went in.
- Text description: "Dash exploring a floor by itself, filmed by a fixed camera, next to its growing
  map. At the end a red obstacle appears on the map, and Dash stops at the foot of a stand."

## Three views

- Fixed camera, phone on the robot and map, in step. They were lined up by motion.
- It's the first 64 of 131.5 seconds, without a cut. The picture says "This is the first half of the
  run". The fixed camera was moved during the rest, so that part stays out.
- Written in the picture: `Phone and tags: recorded, not used for steering`, besides the date, the
  speed and the time since the start.
- **Check a phone view most carefully.** The camera is low and turns all the way round, so it sees
  the whole room. In this one the windows are too bright to show what's outside. Clothes and
  furniture can be seen, which was looked at and accepted before the video went in.
- Text description: "Dash exploring a floor by itself in three views: a fixed camera, the phone on
  the robot, and the growing map."

## Phone on the robot, close up

This clip shows tag 5 from close up, at about six times real speed, while the robot stands still.
The video it comes from has a file date of 2026-12-26 and belongs to no recorded run.

## Replay

- Source: the recording, not a video of a screen.
- Shows: covered cells appearing, current goal, robot with its direction, path by odometry
  (blue) and by phone (orange), time since the start, number of cells.
- The phone's path is drawn as the program's page showed it: in ARKit's own axes, moved to the
  same start and not turned. The picture says `ARKit trajectory, not aligned`. If a path is turned
  to fit, as in `map-run2.png`, the picture has to say that instead.
- Written in the picture: date and time of the run, `Phone: recorded, not fused`, and the speed.
- Colours as in `map-run2.png`, so that readers learn them once.
- Text description: "The map growing as the robot explores, with the paths from wheels and
  phone".

## Architecture

- Boxes: Dash, ROS 2 driver, simulated robot, exploration program, phone app.
- Solid lines for what works. Dashed lines and the word "planned" for AprilTag loop closure,
  fusion and exploration as a ROS 2 node.
- The box of the tag finder has to say that steering by tags is only simulated. Exploration
  program and ROS 2 driver both talk to the robot, but never at once: Dash accepts one connection.

## From video to GIF

```bash
ffmpeg -ss 00:00:20 -t 10 -i full.mp4 -an -map_metadata -1 -filter_complex \
  "fps=10,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse" \
  clip.gif
```

Too large? First fewer seconds, then `fps=8`, then `max_colors=64`.
