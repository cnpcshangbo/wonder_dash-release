---
title: Results
---

# Measured results

All of this comes from one robot. The exploration figures come from six recorded runs, and we have
only one or two of everything else. The runs in the demo videos came later and aren't counted.
[Two more](results-exploration.md#two-runs-in-the-evening) appear only where the table says so. No
distance was checked with a tape, and nobody else has repeated any of it. Where a number is only
the robot's own claim, the table says so.

| What | Result | How sure |
|---|---|---|
| Sensor rate | 25.0 per second, longest gap 0.12 s in 60 s | Noted by the tester, not recorded. Two recorded runs of the present driver had gaps of up to 0.20 and 0.32 s. The six exploration runs had gaps of up to 0.48 s, the two later ones up to 0.7 s |
| One encoder tick | 0.192 mm, give or take 0.005 | One run on camera |
| Drive 0.5 m | 0.496 m | Its own claim, one run, with an older wheel size that reads 7% longer |
| Drive a 0.5 m square | Ends 0.176 m from the start | Its own claim, older wheel size; the real gap was not measured |
| Standing still after the last `cmd_vel` | 0.7 to 0.9 s | Six moves with the [present driver](results-driver.md#the-present-driver), recorded, by the robot's own sensors. 0.5 s of it is the driver waiting |
| New Bluetooth connections | 5 of 10 dropped within 2.6 s, and 3 of 5 three days later | Logged, cause unknown. The driver waits 3 s |
| Exploration, 90 s | 163 to 189 cells of 5 cm covered (0.41 to 0.47 m²), path 2.0 to 2.2 m | Four full runs, by odometry |
| Does it drive towards its goals? | 0.98 to 1.00 m closer per metre driven | Same runs. Median over stretches of half a second |
| Where the time went | 74 to 77% turning on the spot | Same runs |
| Phone against odometry | Median 2.0 and 4.2 cm apart, 7.4 cm at most | The first of these runs. Axes aligned on one half, tested on the other |
| Phone in an earlier 0.25 m square | Missed about 0.4 m of motion | One run, with the phone the wrong way round: its camera faced Dash's head. That is the likely cause, not proven |
| Exploration, 300 s | 497 cells (1.24 m²), path 7.3 m, 75% turning on the spot | One later run, by odometry |

When phone and odometry agree, that doesn't show either of them is right. The first recorded
exploration run is [in this
repository](https://github.com/cnpcshangbo/wonder_dash/tree/main/data/frontier-run2), so you can
check its numbers yourself:

```bash
python3 tools/analyze_exploration.py data/frontier-run2
```

There's more on the [driver tests](results-driver.md), the
[exploration runs](results-exploration.md) and the
[protocol](https://github.com/cnpcshangbo/wonder_dash/blob/main/wonder_dash_driver/doc/protocol.md).

<p align="center">
  <img src="assets/map-run2.png" width="480"
       alt="Map of the exploration run with covered cells, goals and the paths from wheels and
       phone">
</p>
