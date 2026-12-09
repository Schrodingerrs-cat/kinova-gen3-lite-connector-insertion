# Insertion section: internal notes and verification (NOT for the paper)

This file maps every claim in `insertion_methodology_section.md` to the code, config or recorded run that supports it. It also lists the figure assets and the open questions. It names files and functions on purpose. It must not be copied into the paper.

Repository state this was written against: master at `b9306bd`, with local uncommitted edits to `Code/IBVS/config/insertion_refs.yaml` (USB `tip0` without `z`, uncommitted), `go_to_pose.py` and `run_insert.sh`.

---

## 1. Active method: how it was identified

- **Entry path:** harness `Code/harness/stages.py` runs `bash Code/IBVS/run_insert.sh <wire> --via-home` with the extra args from `Code/harness/config.yaml` (none). That runs home, then the post-grasp pose (`go_post_grasp.sh`), then `Code/IBVS/ros2_iface/insert_servo.py --wire <wire>`.
- **Active servo:** continuous mode (default, `--stepwise` is off). The three-view path is active because every wire has a `seated` reference (`seated_ibvs = True`).
- **Not part of the active method** (left out of the paper):
  - `stage()` (stepwise mode) and `gate()`;
  - `insert_with_search()` / `push_depth()` (only used when a wire has no taught seated view; none of the three does);
  - `interactive_seated()` (teaching only, described only as how views were taught);
  - the older joint-space servo, the ArUco state machine in `archive/`, `ibvs_node.py`, and the `ibvs/` state-machine, search and shape-control modules.
- **`check_wall` is effectively inactive.** The board-motion check is off by default (`--board-check`), so `board` is `None`, the plane shift is always 0, and the `shift > 0.006 and pushing` or `shift > 0.016` conditions can never fire. The paper therefore does not describe it as active. It does say the check is switched off (III-K item 8).
- **Final configuration used for results:** insertion runs recorded in `Media/Task/run_20261206_*` with start time at or after 17:56 on 2026-12-06 and:
  - `waypoint_mm = 8.0`;
  - `board_check = False`;
  - aux `nudge_px = [0, 40]` (one aux run with `[0, 35]` at 17:56:20 was excluded);
  - for USB, `tip0` present without `z` (two USB runs with `z = 114.5` excluded: they reported "reached" for a plug that was not seated).
- **Selection is by configuration, not by outcome.** Failures were kept (4 of 25). The index of included runs is `Insertion/evaluated_runs_index.csv`.

---

## 2. Claim to evidence map

| Claim in the paper | Code (`Code/IBVS/...`) | Config or recorded evidence |
| --- | --- | --- |
| Marker centre u_c = mean of corners, side s = mean of four edge lengths | `insert_servo.py: offset()` | |
| Z = fL/s, P(ξ), error e = P(ξ) − P(ξ*) | `offset()` | `marker_side_m: 0.030` in `config/insertion_refs.yaml` |
| f is the mean of fx and fy (about 435 px) | `offset()` uses `(K[0,0]+K[1,1])/2` | f ≈ 435 px is from `Code/IBVS/README.md` ("1 px about 1.4 mm at the wall") and is consistent with 435·30/98 ≈ 133 mm at the entrance. The exact K is not stored in the run folders: **missing** (section 4) |
| Camera and tool translate together; hand-eye translation drops out | `goal_pose()`: `T_goal[:3,3] = T[:3,3] + (T @ T_EC)[:3,:3] @ step` | Only the rotation part of `T_EC` is used. Orientation `hold_R` is taken once in `main()` |
| Orientation held, no tilt or roll control | `goal_pose()`, `main()` | `CLAUDE.md`, `Code/IBVS/README.md` ("Tilt of the tool ... is not controlled") |
| Wall-normal tilt within 0.5° at the post-grasp pose | | Comment in `Code/Grasp/config/grasp.yaml` (levelled 2026-11-21, `Media/IBVS/run_20261121_172647_leveling_post_grasp`) |
| Hand-eye held-out error about 5 mm (marker) to 8 mm (board) | | `Code/Calibration/README.md` (2026-11-19 check). The hand-eye comes from the HW7 calibration (`grasp.yaml: camera`), which the config itself says to re-verify after a remount |
| Sideways-first rule: δ_a = 2.5 mm, at most 5 lateral-only tries | `stage_continuous()` lines with `lat_tries`; `--align-mm 2.5` | `args.align_mm = 2.5` in every `config.json` of the evaluated runs |
| Speed schedule 80 / 15 / 15 mm/s, v_min 10 mm/s, factor 2, near-speed when s ≥ 60 px | `stage_continuous()`: `v = min(speed, max(0.01, 2.0*ng))`, `near_speed` branch | `args.speed 0.08, near_speed 0.015, seated_speed 0.015` in the run configs. Cap 30 mm/s: `--max-contact-speed` |
| Horizon H = 1.2 s, final distance 15 mm, cruise piece under 10 mm becomes a final move, re-send after 0.5 T | `stage_continuous()` signature defaults `horizon=1.2, final_m=0.015`; `final = (n <= final_m or h < 0.01) and not through`; `next_send = time.time() + 0.5*sent["T"]` | |
| Quintic time law, boundary conditions, linear system, T selection, factor 1.875 | `send_smooth()` | |
| σ̇₀ from measured joint velocity | `send_smooth()`: `sd0` from `r.qd` | `/joint_states` subscription in `main()` |
| Straight line, 5 mm waypoints | `Code/Grasp/ros2_iface/robot_ros.py: line_path()` (`max_step 0.005`) | |
| Observation rate about 12 per second | | Computed from `trajectory.csv` of 12-06 runs (mean 12.5 Hz, range 9.5 to 16.7) |
| Pre-insertion tolerance 9 px and 4 px | `arrived()` | `args.tol_px 9.0, tol_side_px 4.0` |
| Waypoint rule ‖e‖ ≤ 15 mm and ‖e_xy‖ ≤ 8 mm | `stage_continuous()`: `through and n <= final_m and ...<= waypoint_m` | `args.waypoint_mm 8.0` |
| Contact stop within 15 mm of the entrance goal counts as arrival | `main()`: `Blocked` handler, `REC.last_to_go <= 15` | |
| Seated stage holds the centre, servoes size, goal centre = first valid frame | `stage_continuous()` with `hold_centre=True` | Seated goal in `insertion_refs.yaml: seated` |
| Camera moves along the line of sight to the marker point | follows from `offset()` with equal centres: P(u₀, Z) − P(u₀, Z*) | Derived here, not separately logged |
| Seated tolerance 1 px, centre 9 px, give up after 6 small corrections | `args.tol_seated_side_px 1.0`, `tol_seated_px 9.0`; `finals > 6` | |
| Marker lost for more than 6 frames aborts; at the seated depth counts as arrived (last size ≥ goal − 4 px) | `stage_continuous()`, `lost > 6` | |
| Following test: κ = 0.3 / 0.5, expected > 4 mm, 0.2 s lag | `check_moved()`; calls with `0.5 if final else 0.3` | |
| Stall test: below 25% of plan for the hold, plan > 2 mm/s, start after 0.5 s, 3 mm overrun, window and hold clipping | `wait_for_move()` | Tested only up to 25 mm/s (comment on `--max-contact-speed`) |
| Stall test only runs in final moves | `wait_for_move` is called only in the `if final:` branch | In the entrance stage, `through=True` makes `final` always false, so only the following test applies |
| Verdict: |s − s*_seat| ≤ 2.5 px (1.0 + 1.5), centre not judged | `main()`: `engaged = ... <= a.tol_seated_side_px + 1.5` | `metrics.json` message in each run |
| Release at 0.4, retreat 150 mm at 80 mm/s with 100/60/30 mm fallbacks, then open fully | `release()`, `back_off()`, `open_fully()`; `--release-open 0.4`, `--back-off-m 0.15` | "opening the gripper" and "backing off 150 mm" in every `ibvs.log` |
| Retreat only if release succeeded | `main()`: `opened or a.no_release` | |
| Fingertip-pair lateral compensation (median of 15, rejected over 25 px) for aux and power | `ibvs/plug.py: finger_pair_x()`, `main()` | `plug_x` in `insertion_refs.yaml`. Many runs print `fingertips not found (0 of 15 frames)`, so it often did nothing (section 4) |
| Tip measurement and goal shift for USB (x and y only) | `ibvs/tip.py: plug_tip(), shift_goal()`, `measure_tip()` | `tip0: {x: 8.9, y: 47.1}` in `insertion_refs.yaml` (uncommitted). Run logs print `plug tip in the camera frame ... (taught grasp: ... out not corrected)` |
| Including `z` for USB shifted the goal about 12 mm short | | Seated goal side 102.3 px without it against 93.2 px with it (`ibvs.log`, run `20261206_175847`); the user judged the plug not seated. The 12 mm figure is computed from the logs, not measured on the plug |
| Plug-tip variation over 31 captures: 17 to 22 mm out (sd about 6), 3 to 8 up/down, 2 to 8 left/right | | `Code/IBVS/README.md` (Correcting for how the plug sits in the grasp). The 31 captures are in `Media/IBVS/poses/`, not re-analysed here |
| Reference views taught by hand placement or with a person in the loop | `Code/IBVS/teach_insert.sh`, `ros2_iface/teach_insert.py`, `interactive_seated()` | `README.md`: depth is taught, never typed |
| Executive: 2 insertion attempts per cable, stall 30 s with less than 1 mm change, timeout 600 s, no retry after release | `Code/harness/config.yaml`, `stages.py`, `core.py` | |
| 25 attempts, 21 reached, per-cable counts, Wilson intervals, no retries | | `evaluated_runs_index.csv`; `task.log` of each harness run. Wilson computed with z = 1.96. A search of the `insert #` lines in all harness logs from 17:56 shows no `#2` |
| Convergence table (pre-insertion errors, handover distance, seated errors, times, durations) | | Computed from `trajectory.csv` and `metrics.json` of the 21 reached runs. Times are measured from the first recorded row |
| Pixel to millimetre conversion | | Z = fL/s with f = 435 px, L = 30 mm, taught seated side; lateral mm per px = Z/f; depth mm per px = Z²/(fL) |

---

## 3. Figure assets

All paths are relative to `insertion_task/`. Copies are in `reports/FinalReport/Insertion/`.

| Fig. | Existing asset | Status |
| --- | --- | --- |
| 1. Setup | `Media/IBVS/photos/photo_20261121_183010.png` (copy in `reference_images/`); the 12-06 task-run webcam frames if recorded; `Media/Task/*/…/screenshots/first.png` shows the wrist view | A clean photo of the whole setup with labels is **missing** |
| 2. Frames | none | Draw it |
| 3. Features and error | `evaluated_runs/*/screenshots/first.png` and `last.png`: marker (green) and goal square (red) overlay | Usable as is, or redraw with labels |
| 4. Architecture | none | Draw it |
| 5. Taught views | `Media/IBVS/poses/aux_insertion point.png`, `auz_pre_insertion.png`, `power insertion.png` (copies in `reference_images/`); the seated and USB views are **missing** as clean images | Capture or crop |
| 6. Sequence | `evaluated_runs/*/videos/servo.mp4`: extract frames at stage changes (stage change times are in `trajectory.csv`) | Make from a video |
| 7. Marker size | `evaluated_runs/*/plots/marker_size.png` | Existing plot. It is dense by the project's plotting rules: redraw one run per figure |
| 8. Image path | `evaluated_runs/*/plots/marker_image_path.png` | Existing |
| 9. Offsets | `evaluated_runs/*/plots/offset_to_goal.png`, `distance_to_go.png` | Existing |
| 10. Final depth error, all attempts | none | Make from `evaluated_runs_index.csv` and the metrics messages |
| Earlier convergence plots | `reference_images/earlier_*.png` (from `Media/good results/pixel_error_plots`) | Come from 12-01 runs with earlier parameters. Do **not** use them as results of the final method |

---

## 4. Missing information and open questions

1. **No independent seating evidence.** There is no sensor and no recorded manual verification for the 25 attempts. The user has reported by eye that an earlier USB configuration reported "reached" for a plug that was not seated. For the final configuration there is no recorded observation of whether the plugs were actually seated. Without it the paper can only state the image-based criterion. Please say whether the 21 "reached" attempts were seated on inspection (per run if possible).
2. **Connector and socket geometry.** Dimensions, tolerances and clearances of the three connectors and sockets are not in the repository. The project brief calls the audio connector a 6.35 mm jack, but a "thin aux barrel" appears in the config comments: which one is it? Needed for III-A and III-B.
3. **Marker placement.** Where each marker is relative to its socket (distance, orientation) is not recorded. The method hides it inside taught views.
4. **Camera intrinsics.** The exact K of the D405 colour stream is read live and not stored per run. Store it or cite the calibration (the Calibration folder checked the factory values against a chessboard: reprojection 0.245 px).
5. **Hand-eye calibration.** The hand-eye is the old HW7 one. `grasp.yaml` says to re-verify it after the camera change. Was it?
6. **How each entrance view was taught.** `Code/IBVS/README.md` says aux and USB entrances were taught and power was taught with a wide-body grasp. The aux entrance additionally carries a hand-tuned 40 px offset (it was 20 px and was moved on 2026-12-06 from 20 to 35 to 40 on request). A different entrance for power and USB was also derived from the seated view in one teaching mode (12 mm back). Which taught value is actually used per wire should be confirmed.
7. **Seated teaching.** For each wire, was the seated view taught with the same grasp that the harness produces? The paper says the plug sits differently each time. The README says the pipeline grasp holds USB about 12 mm further out than the hand-fed one it was taught with. This was found from run logs and is not yet a controlled measurement.
8. **Fingertip detector coverage.** Many aux and power runs printed `fingertips not found (0 of 15 frames)`, so lateral grasp compensation often did nothing for those wires. How often is not tabulated.
9. **Tip correction for power and aux.** No `tip0` exists for them. A power stopgap value was removed on 2026-12-01 at the user's direction.
10. **Retry events.** Earlier harness runs (before 17:56 on 12-06) show second attempts (for example aux and power at 17:36 and 17:40) after a first attempt that had already released the plug. The "no retry after release" rule was added later. The paper only describes the final rule. Confirm that the rule description is right and decide whether to report the earlier retries.
11. **USB failure at 19:40.** `no Cartesian path from home either` happened before servoing started. It is counted as a failure of the attempt but is a planning failure, not a servo failure. Decide whether to count it.
12. **Aux failure at 19:46.** The servo logged `marker lost at the seated depth (last 103.3 px, goal 104.0 px): counting as arrived`, but the final 10-frame measurement then found no marker, so the verdict is NOT_AT_SEATED_VIEW. The two rules disagree on a lost marker. The servo's own arrival and the verdict differ here, so this attempt could be counted either way. Cause of the loss (camera against the board, occlusion) not investigated.
13. **Two power failures (19:21, 19:28).** Both ended with `6 small corrections in a row without arriving`, 3.0 and 4.5 px short of the seated size. Why the corrections did not arrive (plug extension, board give, early contact) is not established.
14. **Reproducibility.** The `config.json` of the evaluated runs lists uncommitted files in `Code/IBVS` (zero to four). The run folders store the full `insertion_refs.yaml`, so the references are reproducible. The code state is the commit named in each `config.json` plus those dirty files, which are not stored.
15. **Statistics.** All 25 attempts come from one day after same-day tuning. No pre-registered protocol, no held-out set, no perturbed condition. The plans ask for 30 nominal plus 30 perturbed trials and the proposal asks for 20 trials per connector. The paper draft makes no claim that meets either.
16. **Contact tests.** Thresholds were chosen by trial and tested at up to 25 mm/s. No test measured detection delay or false-stop rate. The paper states only the rules.
17. **Cycle time.** The harness grasp is not included in the insertion durations given. The proposal's 60 s cycle target would need grasp, home moves and insertion together.
18. **Task B.** No reinforcement learning, force feedback, compliance control or learned policy is part of this method, and the paper does not mention them.

---

## 5. Items in the paper draft that deserve a second look

- **"Hand-eye error about 5 to 8 mm":** the figures are the held-out reconstruction errors of the 2026-11-19 check, not the error of the transform used at run time.
- **"About 300 mm" pre-insertion distance:** computed from the taught pre-insertion size (42 to 43 px gives 304 to 311 mm). Not measured directly.
- **"About 80 mm before the board" for the 60 px threshold:** the README comment says about 80 mm. From f·L/s, 60 px is 217 mm and the entrance is about 130 mm, which gives about 87 mm. The figure is approximate.
- **"One pixel of side length is 1.3 mm" at 130 mm:** from Z²/(fL). The README says 1.4 mm at the wall.
- **"12 mm short" for the USB depth correction:** from a 114.5 against 127 mm tip reading. It is a depth-camera estimate and noisy (the grasp captures differed by only 3 to 4 mm between a pair of tests).
- **The 12 observations per second** are the mean recorded rate, and the control loop itself may run faster.
