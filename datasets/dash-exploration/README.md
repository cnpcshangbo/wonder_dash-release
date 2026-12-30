# Dash Exploration Dataset

Thirty-three real-robot exploration runs with a Wonder Workshop Dash and a
phone camera, collected 2026-12-26 to 2026-12-28 in one indoor room.
AprilTags on the walls and objects act as landmarks. Most runs carry a
prediction or hypothesis written before the robot drove. The A/B runs
(run-027 to run-033) have frozen numeric intervals you can score against
the outcome; some middle runs only carry a short label pointing at a plan
file that isn't included. That's the main use we had in
mind. The tag observations also work for loop-closure and bundle
adjustment exercises, and the labelled failures (bump, knocked, camera
silence) are there for failure-recovery work.

## Companion video

Four A/B runs also have dual-view video: the phone's first-person view
and a fixed room view. Three of them are in this dataset
(gain-session1 is run-027, curves-session1 is run-028, nearest-session2
is run-029); the fourth, gain-session5, is a later run whose numeric
logs aren't included here. The phone view has per-frame timestamps on
this dataset's clock; the room view is only roughly aligned, so check
it against visible motion before syncing the two. Faces are blurred; a
cat that walked through curves-session1 is kept and labelled as a
dynamic obstacle. The video is too large for
this repository, so it lives in two places:

- Hugging Face: <https://huggingface.co/datasets/cnpcshangbo/dash-exploration-video>
- Zenodo: <https://doi.org/10.5281/zenodo.25737084> (DOI 10.5281/zenodo.25737084)

Of the four video runs, only gain-session1 and curves-session1 count
toward the formal experiment.

## What's in here

`index.csv` and `index.json` list one row per run: mode, floor size, time
cap, the pre-run prediction, explored seconds, covered cells, path length,
end reason, and camera-wait count. `stats.json` counts modes and end
reasons.

Each `runs/run-NNN/` folder holds:

- `meta.json`: configuration plus the prediction written before the run.
  Early runs use `hypothesis`/`predicted`/`supported`/`refuted` fields.
- `summary.json`: end reason, duration, covered cells and area, path
  length, final position (`final_xy`), camera waits, the final occupancy grid, and mapped
  AprilTag landmarks or obstacles when tag recording was on.
- `events.jsonl`: goals, tag sightings, avoids, bumps, camera waits and
  recoveries, each with a relative timestamp.
- `snapshots.jsonl`: pose, phase, goal, infrared readings, coverage,
  phone-pose gap, tag estimates, and grids over time. Phase strings in
  early runs are in Chinese, as the explorer printed them.
- `odometry.csv`: pose and coverage pulled out of the snapshots for quick
  loading.
- `tags.jsonl`: AprilTag observations, present in 16 of the 33 runs.
  Earlier runs didn't record tags.

## How the runs were collected

The robot starts at the centre of a square floor area (`floor_m`, mostly
2.0 m) and the occupancy grid uses 0.05 m cells. Four goal rules appear.
`nearest` picks the closest frontier. `gain` picks the goal with the most
new cells per second, predicted from measured speeds. `gain+curves` drives
arcs instead of turning then driving. `gain+avoid` routes around
AprilTag-marked obstacle discs. The 17 `early-explore` runs predate the
goal-rule field and mostly iterate on heading and bounds handling.

A phone mounted on the robot streams camera frames and ARKit pose.
AprilTags are 65 mm tag36h11. Ids 1, 3, 4, 5, 6, 7 are wall landmarks;
ids 0 and 2 mark obstacles. The obstacle radius is 0.15 m in
runs 018 to 022 and 0.30 m from run-023 on; check `meta.json` per run.
Ids 0 and 7 were configured but never observed in these runs. Safety stops cover
sustained bump, knocked detection (the robot turned without its wheels),
infrared thresholds, and camera or pose silence with stop-and-wait
recovery.

The A/B runs (run-027 to run-033) used frozen 90 s predictions: gain 554
(498 to 614) cells, curves 602 (482 to 639), nearest 180 (154 to 214).
Measured: gain 608, 582, 614; curves 647, 627, 636; nearest 161. All of
them landed inside the interval or just above it.

## Coordinates, time, and privacy

Poses are relative to each run's start, and landmark coordinates use the
same start-relative frame. There's no absolute location in the data.
Timestamps are relative seconds from exploration start (`t` in the jsonl
files, `t_rel_s` in `odometry.csv`), all on one clock per run. Records from the prepare phase before exploration start carry negative
`t` (tag records in all 16 tag runs, plus one bump event in run-021),
and tag records continue 2.4 to 5.1 s past the end of exploration. Wall-clock times were removed and only the
calendar date is kept. Runs are renamed `run-001` to `run-033` in
chronological order.

There's no video or image data in this folder. Three runs here (plus one later run) have processed
video in the companion release above; the raw phone and OBS recordings
stayed out at the source. Raw BLE packets and command logs aren't included. Phone positions do
appear as derived fields (`ar`/`phone` in snapshots, `ar_traj` in
summaries, `camera` in tag records), in the same start-relative frame. We grepped every included file for household,
network, and personal-name terms and inventoried the file types; only
`.json`, `.jsonl`, `.csv`, and this README are present.

## Data quality gates

We are defining three data quality gates to record whether a run passes
basic checks before anyone trains on it. The definitions go here so later
dataset and model versions can say exactly which version of the gates
they used.

| Gate | Question it asks | Fields already in this dataset |
|---|---|---|
| Completeness | Are the run's logs, video (where video is claimed) and timestamps all present, and do they cover the whole run? | The per-run files listed above; `has_summary`, `has_tags` and `camera_waits` in `index.csv`/`index.json`; `recording_failed` and `phone` in `summary.json`; `wait` and `phone_lost` entries in `events.jsonl` |
| Consistency | Do the sensors agree with each other in space and time? | `phone_gap_m` and `phone_turn_deg` in `summary.json` and `snapshots.jsonl`, present in 16 of the 33 runs (phone pose against wheel odometry); knocked end reasons in `summary.json` and the index; tag timestamps in `tags.jsonl` |
| Predictive consistency | Was a prediction written before the run, and does the outcome land inside the interval it stated? | `prediction` in `meta.json` for the later runs, `hypothesis`/`predicted` for the early ones; `covered_cells` in `summary.json` and the index, which is what the A/B intervals predict |

Three cautions: The phone pose is a reference, not
ground truth, so a large `phone_gap_m` says the two disagree without saying
which one is wrong. And the room-view video in the companion release is only
roughly aligned in time, as noted above, so it can't carry a tight
consistency check by itself. Completeness also varies in ways you can
already see: run-010 has no summary and empty event and snapshot files, and
only 16 of the 33 runs have tag records. Those are facts about the files,
not gate verdicts.

Predictive consistency needs two more cautions of its own. A run that lands
outside its interval means the prediction was wrong, not that the recording
is bad, so a predictive miss on its own won't drop a run from training; gate
v1 has to say how, if at all, predictive status affects training selection,
and until then it is recorded separately from the other two gates. Also,
the public files can't prove a prediction was written before the run,
because wall-clock times were removed. For these 33 runs that order rests
on our statement. Gate v1 must name the evidence it accepts for future
runs, and runs with no stated interval get `not_applicable` for this gate
rather than a pass or a fail. The same value covers consistency for runs
without the sensor data that gate needs.

### Status and versioning

The definitions above are **gate v0**, dated 2026-12-29. Gate v0 sets no
numeric thresholds, and no run in this release has a formal pass or fail
verdict under any gate. If a run has no gate record, read that as "not
checked", never as "passed".

Gate v1 will be the first version that freezes numeric thresholds (for
example, how much missing log data or camera silence completeness tolerates,
and how large `phone_gap_m` may get) and publishes a verdict for each run.
When that happens, the index becomes the primary record, because every run
has an index row even when it has no `summary.json` (run-010 doesn't).
`index.csv`/`index.json` will gain `gate_version`, `gate_completeness`,
`gate_consistency`, `gate_predictive`, `gate_checked_on` and `gate_notes`
columns/fields. Each gate gets one of `pass`, `fail`, `not_checked` or
`not_applicable`; the notes column carries the short reason when a gate fails. Where a run does have a
`summary.json`, a `quality_gates` object there will mirror the index row,
and the two have to agree. Model cards for models trained on this data
should state the gate version and the per-run status of their training
runs the same way.

This section is the canonical changelog for the gates. A change to a
definition or a threshold gets a dated entry here and a new version number:
definition-only changes before thresholds freeze become gate v0.1, v0.2 and
so on, and gate v1 stays reserved for the first frozen thresholds with
per-run verdicts. Verdicts keep the version label they were judged under,
so a run judged under gate v1 doesn't silently become a gate v2 run when
the definitions move.

- 2026-12-29, gate v0: initial definitions of the three gates. No numeric
  thresholds, no per-run verdicts.

### Planned test of the gates themselves

Definitions alone don't show the gates help. The test we plan is to train
the same model recipe twice, once on runs that pass the gates and once on
a same-sized set drawn without regard to gate status, holding out the same
runs from both,
and then drive both policies on the real robot under the same conditions.
That needs gate v1 verdicts first, plus enough runs to draw both training sets. It hasn't been done, and nothing in this dataset should be read as
evidence that gate-filtered training works better. We'll publish the result
either way when it exists, including if the gates make no difference.

## Limitations

One room, one robot, 33 runs, about 37 minutes of explored time. This
isn't a training-scale corpus; it works best as a calibration and
validation set. Odometry drifts and the phone pose is a reference, not
ground truth. Nobody has tape-measured the landmark positions yet.
Run-010 has no summary and empty event/snapshot files; the reason
wasn't recorded. Run-011 is the labelled connection-failure episode. Early runs used evolving code; where
`meta.json` carries a source hash, it identifies the explorer version.

## License

CC BY 4.0. The wonder_dash code is Apache-2.0. If you use the data,
cite the wonder_dash repository.
