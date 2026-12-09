# INTERNAL technical verification appendix: NOT FOR THE PAPER

Supporting references for `integration_section.md`. Each claim of the paper section is mapped to its source (code, configuration, run folder). Paths are relative to `insertion_task/`. Paper text must not contain any of these identifiers.

## 1. Where each statement comes from

| Paper statement | Evidence |
|---|---|
| Sequence per cable: grasp, home, post-grasp, servo, home | `Code/harness/stages.py` (`_pick`, `_insert`), `Code/IBVS/run_insert.sh` (`--via-home`), logs in `Media/Task/run_*/task.log` |
| Next cable in a fixed order (power, aux, USB-A) | `Code/harness/config.yaml` (`wires`, `random_order: false`), `core.py` (`InOrder`); earlier runs used random order (`rng.choice`) until 2026-12-06 18:32 |
| Absent cable: one look, no retry | `config.yaml` `absent_after: 1`; `stages.py` regex on the grasp node's "no sticker-sized colour marker / no <colour> marker pixels" message; e.g. `Media/Task/run_20261206_152818/state.json` |
| Pick: at most 2 attempts; insert: at most 2 | `config.yaml` (`pick.max_attempts`, `insert.max_attempts`) |
| Two consecutive cable failures stop the run | `config.yaml` `max_consecutive_wire_failures: 2`; `core.py` `Task.run` |
| Complete only if one cable completed and the rest done or absent | `core.py` end of `Task.run` |
| Failure classes (perception, transient, unsafe, fatal, absent, dropped, released) and their responses | `core.py` header comment and `Task.run_wire` |
| Insertion never retried after release | `stages.py` (`released` kind when the servo log contains "opening the gripper" and the outcome is not a success); `core.py`; test `tests/test_core.py::test_released_plug_is_never_inserted_again` |
| Wrist-camera check after lift: tips < 0.20 m and table − tips > 0.08 m | `Code/Grasp/config/grasp.yaml` `hold_check`; `Code/Grasp/ros2_iface/grasp_node.py` `_object_in_hand` (region rows 400–480, cols 340–510 for the tips) |
| (Not in the paper) check repeated at home before the servo | `stages.py` `_insert` (`verify_hold`); **disabled in `config.yaml` (`verify_hold: false`, comment 2026-12-06) in the committed final configuration**, so no `insert_N/hold_check.txt` exists in any run; the last `dropped` event is `run_20261206_165858` |
| Finger check never confirms | every `GRASP_REPORTED_HELD` detail in `state.json` reads "finger check: no" (60 of 60 picks reported held) |
| Grasp "not confirmed by either check" counted as held | `grasp_node.py` execute path: returns a message instead of raising (observed from 17:30 on); 9 occurrences (6 aux, 3 power); evidence `Media/Task/run_20261206_173042`, `173324`, `175847`, `181840`, `182700`, `182837`, `185428`, `190618`, `194305` |
| Colour identification: green USB-A, pink aux, blue power; HSV ranges | `Code/Grasp/config/cables.yaml` (`cables:`) |
| Close views: 3 views over the cable, mean of the views that see it | `cables.yaml` `views.list`, `average_views: true` |
| Grasp search over jaw position, yaw, depth with antipodal/collision/opening constraints | `Code/Grasp/PIPELINE.md` section 5.2, `housing_grasp/color_marker.py` `grid_grasp_search` |
| Table-plane RANSAC, DBSCAN marker clusters, ICP merge of views | `PIPELINE.md` sections 2–3 |
| Scan poses | `PIPELINE.md` says 7 recorded joint poses; run logs say "6 scan views" (e.g. 15:28 run). Inconsistent: confirm before stating a number in the paper |
| Servo stages: pre-insertion, entrance, seated | `Code/IBVS/ros2_iface/insert_servo.py` (`stage_continuous`, `main`); trajectory `stage` column |
| Reference features per socket: marker centre and apparent size, taught | `Code/IBVS/config/insertion_refs.yaml` (`pre`, `insert`, `seated`, `plug_x`, `nudge_px`); marker side 30 mm, ids aux 11, USB 12, power 10 |
| Sideways-first rule | `insert_servo.py` `--align-mm` default 2.5 |
| Entrance accepted within 15 mm of the goal when sideways/up-down error ≤ 8 mm | `insert_servo.py` `--waypoint-mm` default 8.0 (commit b1e2f2b; earlier fixed 3.5 mm froze USB runs) |
| Contact inferred from non-following motion | `insert_servo.py` `check_moved`, `wait_for_move` (stall below 25% of planned speed, hold ≤ 0.4 s), moves under 4 mm not judged; `check_wall` (marker plane shift > 16 mm, or > 6 mm while advancing and marker < 40% as close) |
| Seated stage end: marker size within 1.0 px (+ 1.5 px) of taught size; centre not judged | `insert_servo.py` (`--tol-seated-side-px` 1.0; `engaged = abs(side error) <= tol + 1.5`) = 2.5 px |
| No independent seating sensor | `CLAUDE.md` status; outcome text "no seating sensor, not a verified insertion" in every `metrics.json` |
| Release: partial, back-off 150 mm, then fully open | `insert_servo.py` `release(position)`, `open_fully`, `--release-open` 0.4, `--back-off-m` 0.15; commit d90ba1a |
| In-plane plug offset measured and goal shifted | `insert_servo.py` (finger x vs `plug_x`; depth-camera tip measurement replaces it when `tip0` exists); `ibvs/tip.py` `shift_goal`; USB-A `tip0 {x: 8.9, y: 47.1}`; aux and power have none; depth (`z`) compensation is off because `tip0` has no `z` |
| Distance-to-goal watchdog: flat < 1 mm for 30 s | `Code/harness/watch.py`, `config.yaml` `stall_s`, `stall_mm`; derived from the two USB freezes (7.5 ± 0.5 mm flat for 70–400 s) and good insertions (5–16 s in the insertion stage) |
| Arm speed: scan and moves at a 70 deg/s peak | `Code/Grasp/config/grasp.yaml` `motion.joint_speed_deg_s: 37`, `max_joint_vel_deg_s: 70`; `Code/IBVS/ros2_iface/go_to_pose.py` `--speed-scale 14`, `trajectory_times(..., min_interval=0.005)`. Changed 2026-12-06 19:41; only run 194305 (and later) ran at these speeds |
| Shared calibration | hand-eye from `Code/Calibration/` (results folder); not re-verified here |

## 2. How the statistics were computed

- **Source:** `Media/Task/run_*/state.json` (`history`: phase, attempt, ok, kind, detail, seconds). 44 run folders with a state file, 40 with a recorded stage.
- **Pick counted** unless the failure kind is `absent` (cable not on the table) or `fatal` (arm not homed: infrastructure). Success = the grasp reported held (60 of 65).
- **Insert counted** unless: kind `wrong` (cable-identity check, later removed), kind `dropped` (hold check), no metrics (`NO_METRICS`, early version), or the two invalid empty-gripper retries in `run_20261206_173324` (aux insert #2, power insert #2, "REACHED_SEATED_VIEW" with no plug: IBVS logged "fingertips not found (0 of 15 frames)" and "no plug tip from the depth camera").
- **Success of an insertion attempt** = outcome `REACHED_SEATED_VIEW` (depth proxy). Early `ADVANCED_TO_DEPTH` outcomes appear only in hand runs.
- **Final configuration** = runs from `run_20261206_184232` (18:42) on, i.e. after the partial-release change at 18:41. The 70 deg/s setting applies only from 19:41.
- **Cable-level** = pick reported held, then the first insertion attempt's outcome.
- **Complete-run time** = sum of recorded stage seconds (excludes operator pauses and the start-up of each run).

Results of that computation:

| set | power | aux | USB-A | total |
|---|---|---|---|---|
| all valid: picks held | 26/27 | 15/19 | 19/19 | 60/65 |
| all valid: insertion attempts / reached | 15 / 9 | 12 / 9 | 14 / 12 | 41 / 30 |
| final configuration: picks held | 13/13 | 5/5 | 4/4 | 22/22 |
| final configuration: first attempt reached | 4/6 | 3/4 | 2/3 | 9/13 |
| mean pick / insert time, all (s) | 71 / 64 | 71 / 65 | 67 / 99 | |

Pick confirmation level: power 23 camera-confirmed, 3 unconfirmed, 1 failed; aux 9, 6, 4; USB-A 19, 0, 0.

Complete 3-cable runs (all three done): `run_20261206_173324` 534 s (two invalid retries), `175847` 412 s, `183346` 422 s, `184232` 390 s. `run_20261206_194305` (aux failed): 329 s.

Hand-launched servo runs with metrics (identified as not matching the start time of any run copied under `Media/Task/*/*/insert_*/ibvs_run/`): aux 16 (8 seated view, 5 advanced to depth, 2 stopped, 1 not at seated view); USB 17 (8, 2, 6 stopped, 1); power 16 (4 seated view, 1 advanced, 3 completed at entrance, 7 stopped, 1 teaching); plus 10 runs without cables. Harness-launched servo runs with metrics: aux 14 (11 seated view, 2 not, 1 stopped), power 18 (12, 6), USB 15 (13, 2 stopped); these include the two invalid retries.

## 3. Observed failures and the evidence for each

| Failure | Evidence |
|---|---|
| Wrong cable grasped (green range accepted the power plug's boot) | run 15:33 (`Media/IBVS/usb/run_20261206_153441_insert_usb/screenshots/first.png`: blue-booted plug held for the USB socket); hue medians in `Code/Grasp/PIPELINE.md` section 0b |
| USB-A stall at the entrance (3.5 mm sideways/up-down rule never met; 7.5 ± 0.5 mm flat for 70–400 s) | `Media/IBVS/usb/run_20261206_153441...` and `..._160626...` trajectories; fixed by `--waypoint-mm` 8 (commit b1e2f2b); run 160154 usb insert 481 s |
| Seated depth short after contact: "wall giving way: marker plane moved 10.8 mm (aux) / 21.8 mm (power)" | `Media/Task/run_20261206_173324/{aux,power}/insert_1/ibvs.log` |
| Marker lost (marker 11 not in frames, marker 12 seen) | `Media/Task/run_20261206_162719/aux/insert_1` |
| No motion path to target (USB-A) | `Media/Task/run_20261206_193451/usb_a/insert_1` ("no Cartesian path from home either") |
| Plug lost before the servo | `Media/Task/run_20261206_165858/power/insert_1` (hold check: tips 0.361 m) |
| Grasp closed on nothing | aux ×4 (runs 162719 #2, 171301 #1 and #2, 172539), power ×1 (run 172017) |
| Plug protrudes further than taught (126–139 mm vs 114.5 mm taught-run reading) | servo logs "plug tip in the camera frame ... out N mm" in `Media/IBVS/usb/run_20261206_*` |

## 4. Statements deliberately not made in the paper

- No claim that any insertion was physically verified.
- No performance figure with a confidence interval (n too small, configuration changed between runs).
- No recovery mechanism beyond those in Table "Failure detection" of the paper; the harness does not re-grasp after a servo failure that already released the plug.
- The hold check (disabled) and the cable-identity check (removed). The cable-identity check (colour counts between fingertips) existed from 16:49 to 17:2x and is not part of the final workflow; its single logged trigger ("wanted aux … most visible colour power", `run_20261206_164810`) was not verified as a true wrong cable.
- The 7-pose / 6-view discrepancy is left unstated.

## 5. Known differences between documentation and code (to resolve)

0. **Empty-gripper retry.** With `verify_hold` off, `Task.run_wire` retries the insert phase after `transient`/`unsafe` failures once the operator has emptied the gripper (`recover` with hand-over), so the servo runs with nothing held (cf. `run_20261206_173324` insert #2, before the `released` rule). Not a paper feature; flagged for a decision (paper section 9, item 14).
1. `Code/Grasp/PIPELINE.md` still documents `/grasp/*` modes that were archived on 2026-12-03 and a 10 deg/s joint speed (now 37 deg/s average); the cables flow is described in `cables.yaml` comments.
2. `Code/IBVS/README.md` says the push-in stage was untested (2026-11-27); the 2026-12-01 to 12-06 runs exercised it for all three wires.
3. The aux/power `tip0` references are absent; the depth (`z`) part of `tip0` for USB-A was removed by a later edit.
4. Code changed during the data collection: partial release (18:41), faster speeds (19:41), `released` rule (before 19:19). Runs before those dates used the earlier behaviour.
