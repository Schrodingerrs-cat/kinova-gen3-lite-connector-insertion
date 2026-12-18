# Vision-Guided Cable Connector Insertion

**Kinova Gen3 Lite · eye-in-hand RealSense D405 · ROS 2 Humble**

An end-to-end robotic workflow that finds a colour-coded cable connector, grasps it by its housing, carries it to a fixed socket board, and inserts it with image-based visual servoing. Three connectors are handled: **power**, **aux (3.5 mm audio)** and **USB-A**. Some of them may be missing from the table; the system finds out which and works with what is there.

> **Status, stated plainly.** The full cycle (locate → grasp → transfer → servo → release) runs on the real arm for all three connectors. There is **no independent seating sensor**, so a finished cycle is reported as *"seated view reached"* (the marker looks the way it does at the taught depth), never as a verified insertion. See [Results](#results-and-what-they-do-not-show).

---

## How it works

```mermaid
flowchart LR
  A[Scan<br/>colour + depth] --> B[Locate cable<br/>by sticker colour]
  B --> C[Close views<br/>grasp planning]
  C --> D[Grasp + lift<br/>wrist-camera check]
  D --> E[Home →<br/>post-grasp pose]
  E --> F[IBVS<br/>pre-insertion → entrance → seated]
  F --> G[Partial release,<br/>back out, open fully]
  G --> A
```

| Stage | What it does |
|---|---|
| **Perception** | Colour stickers (green = USB-A, pink = aux, blue = power) are segmented in the depth-registered scan; the cluster above the table plane gives the cable position. Three close views refine it. A cable whose colour is not found is declared *absent* and is not retried. |
| **Grasp** | A search over jaw position, yaw and closing depth on the housing (antipodal contact, opening limits), then a top-down grasp and lift. |
| **Transfer** | The arm goes home, then to a fixed post-grasp pose in front of the board. The cable that was **grasped** (not the one requested) picks the socket marker. |
| **Visual servoing** | An image-based servo drives the socket's ArUco marker to taught image references in three stages. With no force sensor, contact is detected when the arm does not follow a command or the board yields. |
| **Release** | The gripper opens partway, the arm backs out 150 mm, then the gripper opens fully (so the fingers do not knock neighbouring cables). |

Cables are processed in a configurable order (default: power, aux, USB-A), each with retries, a persistent run state you can `--resume`, and a stop after two cables fail in a row.

## Results (and what they do not show)

### 2026-12-01 to 2026-12-06

Integrated runs, logged under `Media/Task/`:

| | Power | Aux | USB-A | All |
|---|---|---|---|---|
| Grasps reported held | 26 / 27 | 15 / 19 | 19 / 19 | **60 / 65** |
| Seated view reached, all valid attempts | 9 / 15 | 9 / 12 | 12 / 14 | **30 / 41** |
| Seated view reached on first attempt, final configuration | 4 / 6 | 3 / 4 | 2 / 3 | **9 / 13** |

- Complete three-cable runs took **6.5 to 8.9 min** of stage time (before the arm speed-up); one run at the final speeds took 5.5 min with one cable failed.
- These are attempt counts under a configuration that changed between runs, not a controlled benchmark. Trial counts are small, so no confidence intervals are claimed.
- In 9 of the 60 held grasps neither the finger check nor the wrist camera confirmed the plug.
- Observed failure modes: grasp closed on nothing (aux 4, power 1), seated depth short after a contact stop (power 6, aux 2), marker lost (1), a plug lost in transit (1), one early servo stall, and a wrong cable grasped once when the requested colour was absent.

Details, definitions and exclusions: [`reports/FinalReport/Harness/integration_section.md`](reports/FinalReport/Harness/integration_section.md).

### 2026-12-10

Later integrated runs, logged under `Media/Task/run_20261210_*` (13 runs with at least one grasp). The configuration differs from the table above, so the two are **not pooled**.

| | Power | Aux | USB-A | All |
|---|---|---|---|---|
| Grasps reported held | 13 / 13 | 10 / 10 | 10 / 11 | **33 / 34** |
| Seated view reached, all valid attempts | 2 / 12 | 10 / 10 | 7 / 14 | **19 / 36** |
| Seated view reached on the first attempt | 2 / 11 | 10 / 10 | 2 / 9 | **14 / 30** |

- Only **2 runs** completed all three cables (`run_20261210_100346`, `run_20261210_101537`), at 5.6 and 4.7 min of stage time. 11 runs were incomplete, interrupted or stopped.
- **Power** reached the seated view in 2 of 11 cycles. The other 9 cycles ended short of it after the servo released the plug. In one of them the marker was lost first (marker 10 not seen, only 11) and the retry also ended short.
- **Second attempt:** every USB-A cycle that was retried reached the seated view (5 of 5), so USB-A ended seated in 7 of 9 cycles (one run was interrupted before its retry). The one power retry did not.
- **Aux** reached the seated view on the first attempt in all 10 cycles.
- **USB-A** lost the marker on the first attempt in 6 of 9 cycles. The retry from home reached the seated view in all 5 that were retried (one run was interrupted). One cycle ended short of the seated view.
- **Human-checked seating:** the operator checked by eye that the cables were physically seated, in about 90% of cycles. This is an observation, not a logged measurement: no per-cycle record of it exists, and the seated-view counts above are the only logged outcome. It means the image-based check understates real insertion, most visibly for power (seated view in 2 of 11 cycles).
- Counting rules: a valid attempt is one that ended with an outcome (seated view reached, not reached, or marker lost). A cycle with no servo outcome (`NO_METRICS`, 1 USB-A) is excluded. One USB-A grasp error was retried and held, and is counted as one failed grasp. Runs interrupted before any grasp (2) and one run folder without a state file are not counted. Power cycles interrupted after the grasp (2) count as held grasps but have no servo attempt.
- Same caveats as above: attempt counts under a changing configuration, small trial counts, no seating sensor.


## Quick start

Needs the Kinova arm powered with the e-stop in reach, the D405 camera, ROS 2 Humble and the `ros2_kortex` driver (see `CLAUDE.md` for the hardware notes).

```bash
# Terminal 1: arm driver, camera, MoveIt, grasp node (motion enabled)
cd Code/Grasp && ./run_ros.sh dry_run:=false

# Terminal 2: the whole task, every cable
cd Code && source IBVS/ros_env.sh
python3 harness/run_task.py --live

#   --wire power aux      only these cables, in this order
#   --resume Media/Task/run_<time>   continue an interrupted run
#   --no-ui               no live window
#   (no --live)           dry run: the scan still moves the arm; grasp and servo are skipped
```

One persistent window shows the camera view with the detections, the servo goal and the joint states, and writes `overlay.mp4` and `dashboard.mp4` next to the run log. Every run is saved under `Media/Task/run_<time>/` (state, log, per-stage folders, copies of the servo runs).

Tests (offline, no robot):

```bash
python3 -m pytest Code/harness/tests -q
cd Code/Grasp && python3 -m pytest tests -q
cd Code/IBVS  && python3 -m pytest tests -q
```

## Repository layout

```
Code/
  Grasp/         colour-based localisation, grasp planning and execution   (README.md, PIPELINE.md)
  IBVS/          image-based servo, insertion stages, run scripts          (README.md)
  harness/       task runner: sequencing, retries, run state, live UI
  Calibration/   hand-eye and camera calibration
  Teleop/, RL/   supporting tools and work in progress
plan/            specs: Task A (IBVS + search), Task B (Isaac Sim RL), shared primitives
research/        literature review and integration write-ups
reports/         final report: LaTeX source, figure scripts, figures, videos
presentation/    course slides and grasp demo video
Media/           run evidence: logs, metrics, plots, videos (layout in Media/RULES.md)
Sim/             simulation work
CAD_files/       connector models
source/          project proposal and setup photos
CLAUDE.md        project rules and constraints
```

## Safety and honesty rules the project follows

- **No force sensor:** jams are inferred from commanded versus actual motion. The socket board must be clamped.
- **No unmeasured constants:** values not measured stay unset and block their stage.
- **Alignment is not insertion:** success needs an independent seating check. Until one exists, results are labelled *seated view reached*.
- **Failures are kept:** failed and interrupted runs stay in `Media/` with their logs.
- Keep the e-stop within reach for every run on hardware.

## Known limitations

No independent seating verification; image references are taught per socket with one grasp; the finger-position check confirmed none of the logged grasps, so the wrist camera is the only grasp confirmation and it is marginal for the thin aux plug; green and blue sticker hues overlap, so a wrong plug can be accepted when the requested one is absent; the connector is not re-checked between the grasp and the servo.

## Further reading

- Grasp pipeline: `Code/Grasp/README.md`, `Code/Grasp/PIPELINE.md`
- Servo stages and run commands: `Code/IBVS/README.md`
- Plans: `plan/`
- How runs are recorded: `Media/RULES.md`
- Final report: `reports/FinalReport/` (`FinalReport.tex`)
- Slides: `presentation/`
