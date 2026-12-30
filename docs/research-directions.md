# Research directions

Questions this platform might help to answer. **None of them is answered here.** For each: what
exists, what is missing, and a first test that could also fail.

> A note on reading this: we haven't searched the literature systematically. The works named here
> are starting points, not proof that a question is open. Do that search first, before calling
> anything new.

## Where things stand

| | |
|---|---|
| Done | Driver for one robot. Six recorded [exploration runs](results-exploration.md), four of them over the full 90 s, with the phone's position recorded beside them. The [data of one](https://github.com/cnpcshangbo/wonder_dash/blob/main/data/frontier-run2/README.md) is published. Later runs of up to 300 s, the longest with printed tags found while driving |
| Only simulated | The rule `soonest`, which counts the time to turn. Steering around [obstacles with printed tags](obstacles.md) |
| Planned | AprilTag loop closure, sensor fusion, bundle adjustment |
| Not started | Learned exploration, any study with students, a second robot |

One robot and a handful of runs can't support a paper. Every direction below needs repeated runs
with ground truth.

## What makes the platform interesting, and what limits it

| For | Against |
|---|---|
| Mass-produced, nothing to build, so others can repeat a result without building the same robot first | Unofficial protocol; the maker can change it |
| Phones bring camera, motion sensors and a position estimate | ARKit is closed: we see its answer, not how it got there |
| Slow and light | 0.1 to 0.2 m/s, flat floor, small rooms |
| Cheap sensors with real faults | Three infrared sensors that see up to about 20 cm |

Closest earlier work we know: [OpenBot](https://www.openbot.org) (Müller and Koltun, 2021) uses a
phone as the brain of a robot with a body you build;
[Duckietown](https://doi.org/10.1109/ICRA.2017.7989179) (Paull et al., 2017) is an open platform
for teaching autonomy. The difference here is a robot from the shop that stays unchanged. Whether
that difference matters for learning or research is itself an open question.

## 1. Exploration when turning is expensive

How much does an exploration rule gain when it counts the time to turn, on a robot
that turns slowly?

- Have: four real runs of 90 s with the nearest-frontier rule: 74 to 77% of the time went into
  turning. In simulation, on a floor of 1.8 m, counting the turn covered 389 cells instead of 216
  (medians of 80 runs each). Both rules are in
  [exploration/](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/README.md).
- Also: [one real run](results-exploration.md#two-runs-in-the-evening) of 79 s with a third rule
  that counts the turn, too. It spent 36% of the time turning, but on a larger floor setting.
- Missing: runs of both rules on the real robot under equal conditions, several floors, obstacles.
- First test: both rules, at least five runs each in mixed order, prediction written before.
- Risk: real floors end the paths that look good on an empty one.
- Careful: costs that include turning are an obvious idea and probably well studied. The
  contribution would be a careful measurement, not the rule.

Status: one real run, no comparison yet. Start: Yamauchi, 1997.

## 2. When should a robot go back?

Driving to a known marker repairs the position but costs time for exploring. When is
it worth it?

- Have: a [design](apriltag-loop-closure.md), and one observation: exploring for new floor
  only, the robot came back to an earlier place twice in four runs of 90 s, by chance.
- Also: tags found from the driving robot, by a newer version of the program than the one here.
- Missing: recognising a place, correction, ground truth. That is most of it.
- First test: on the same floor and for the same time, "never go back" against "go back after
  a fixed distance". Measure the true error at tape crosses *and* the covered area.
- Risk: the robot's own heading may be so good over short paths that there is
  nothing to repair.

Status: planned. This is the heart of active SLAM. Start: Placed et al., 2023 (survey);
Carrillo et al., 2012, on measuring uncertainty; Cadena et al., 2016, on SLAM in general.

## 3. Noticing when the phone is wrong

Phone tracking can fail without a warning. Can cheap wheels notice it in time?

- Have: seven runs. In one the phone missed about 0.4 m of motion, probably because its camera was
  covered. In the six exploration runs, with the axes fitted to the first 30 s, phone and wheels
  stayed 1 to 5 cm apart in the rest of each run (median), at most 11 cm. In the first turn of one
  run the phone shifted by about 5 cm, and we can't explain it. A simple alarm exists: 12 cm of
  disagreement for 2 s. It never went off in them, and it hasn't met a real failure.
- Missing: many more failures, caused on purpose and labelled: covered camera, bare walls,
  darkness, fast turns, a slipping phone.
- First test: provoke each failure ten times, and do as many normal runs. Set the alarm limit
  on half of them, and count missed and false alarms on the other half.
- Risk: slipping wheels look the same as a failing phone.

Status: idea, with seven recordings.

## 4. Lining up a phone that sits differently every time

A phone held by rubber bands sits a little differently each time, and its axes point
elsewhere in each run. How well can a robot find both by itself, from its first metre of driving?

- Have: six runs and a
  [program](https://github.com/cnpcshangbo/wonder_dash/blob/main/exploration/phone_map.py) that
  finds both while driving. With what it knew after 30 s, phone and wheels stayed 1 to 5 cm apart
  in the rest of each run (median), at most 11 cm. In our first run the angle was 184.6° after 10
  to 45 s and 180.1° after 45 to 90 s.
- Missing: the true angle, repeated mountings.
- First test: ten mountings, each measured with a ruler and a square as well.
- Risk: the phone slips during the run. Then there's no single right answer.

Status: started. Useful for everything else here, whether or not it is new.

## 5. Learned exploration against simple rules

Does a learned rule explore better than a good simple rule, *on the real robot*?

- Have: two simple rules to compare against, and a fast simulated robot, also among boxes.
- Missing: a simulator with slip and as slow as the real robot; training; everything after it.
- First test: in simulation, against the *better* simple rule, on floors never used in
  training. Then, unchanged, on the real robot.
- Risk: the simple rule is already close to the best on a small floor. That would
  be worth reporting too.

Status: idea. Start: Chaplot et al., 2020.

## 6. Robotics lessons without building

When assembly is taken away, do students learn more about algorithms and
experiments, or do they lose something that building teaches?

- Have: a [course outline](course.md) that nobody has been taught with.
- Missing: a school or university as partner, tested teaching material, and a way to measure
  learning.
- First test: a small trial with a few students to find what breaks. Only then a comparison,
  with the same test before and after in both groups.
- Risk: the robot's own problems, such as dropped connections, take the time that
  assembly used to take.

Before any data about people: approval by the responsible ethics board; for minors, consent of
the parents and of the students themselves; no names, faces or voices in the data.

Status: idea. No claims about learning can be made today. That includes "low-cost": the price
of robot, phone and computer together hasn't been compared with other platforms.

## 7. When does a run count?

Student and hobby robots produce plenty of data of unknown quality. Which simple
rules decide whether a run can be used, and do different people reach the same decision?

Our rules so far. A run is accepted for a question, not in general:

| Rule | Exploration run of 2026-12-26 |
|---|---|
| Prediction and limits written before the run | Yes |
| Exact program and settings kept with the data | Yes |
| All raw data recorded, with times | Yes |
| Reason for the end is known | Yes, time limit |
| Differences from the plan are listed | Yes |
| Truth measured independently | No. No tape readings |
| Accepted for | "Does it steer towards its goals?" Yes. "How accurate is its position?" No |

An earlier exploration run, which wasn't recorded, fails almost every row. It can't even show
what went wrong in it.

- Missing: more runs, more people, a check of whether the rules catch bad data.
- First test: give twenty recordings, some with planted faults, to several people, and count
  how often they agree and what they miss.

Status: rules in use for our own runs, not evaluated.

## Before calling something a result

- At least five runs per condition, all of them reported.
- Ground truth from a tape, floor marks or a fixed camera.
- A second robot, and better still a second group.
- Prediction, program and recording published together.

## References

- C. Cadena et al., "Past, Present, and Future of Simultaneous Localization and Mapping: Toward
  the Robust-Perception Age", *IEEE Transactions on Robotics* 32(6), 2016, pp. 1309–1332.
  [doi:10.1109/TRO.2016.2624754](https://doi.org/10.1109/TRO.2016.2624754)
- H. Carrillo, I. Reid and J. A. Castellanos, "On the comparison of uncertainty criteria for
  active SLAM", *ICRA*, 2012, pp. 2080–2087.
  [doi:10.1109/ICRA.2012.6224890](https://doi.org/10.1109/ICRA.2012.6224890)
- D. S. Chaplot, D. Gandhi, S. Gupta, A. Gupta and R. Salakhutdinov, "Learning to Explore using
  Active Neural SLAM", *ICLR*, 2020. [arXiv:2004.05155](https://arxiv.org/abs/2004.05155)
- M. Müller and V. Koltun, "OpenBot: Turning Smartphones into Robots", *ICRA*, 2021, pp.
  9305–9311. [doi:10.1109/ICRA48506.2021.9561788](https://doi.org/10.1109/ICRA48506.2021.9561788)
- L. Paull et al., "Duckietown: An open, inexpensive and flexible platform for autonomy education
  and research", *ICRA*, 2017, pp. 1497–1504.
  [doi:10.1109/ICRA.2017.7989179](https://doi.org/10.1109/ICRA.2017.7989179)
- J. A. Placed et al., "A Survey on Active Simultaneous Localization and Mapping: State of the Art
  and New Frontiers", *IEEE Transactions on Robotics* 39(3), 2023, pp. 1686–1705.
  [doi:10.1109/TRO.2023.3248510](https://doi.org/10.1109/TRO.2023.3248510)
- B. Yamauchi, "A frontier-based approach for autonomous exploration", *CIRA*, 1997, pp. 146–151.
  [doi:10.1109/CIRA.1997.613851](https://doi.org/10.1109/CIRA.1997.613851)
