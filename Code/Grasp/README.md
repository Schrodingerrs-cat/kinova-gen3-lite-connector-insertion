# Grasp pipeline (Task A): colour marker on the cable head -> grasp

Every stage, switch, parameter and limit is described in [`PIPELINE.md`](PIPELINE.md). Terminal-by-terminal commands to test every mode and combination: [`TESTING.md`](TESTING.md).

A teal-marker sticker on the TOP face of the connector head marks the grasp. No connector dimensions are configured: the housing width is
measured from the colour image around the sticker. The earlier depth-based housing planner and optimizer are archived in
[`archive/old_depth_pipeline_20261107/`](archive/old_depth_pipeline_20261107/README.md).

## The mode: head (the only one left)
| mode | scan | how the grasp is found | needs | status |
|---|---|---|---|---|
| `head` | 7-pose scan = point cloud for the cable's LOCATION only (sticker colour: usb_a green, aux pink, power blue), then 3 close views (down, left and right tilted in) | coloured pixels only: rectangle round the colour blob -> jaws along the fixed jaw direction (`config/cables.yaml`); fingertips just above the crib top | `config/cables.yaml`, colour stickers, the camera on AUTO white balance (the colour ranges were tuned on it) | ran on the arm; results in `../../Media/Grasp/` |

The other modes (`cloud`, `model`, `cad`, `strip`, the old head grid search, `/grasp/pick`, `/grasp/view`, `/grasp/execute_proposal`) were ARCHIVED on 2026-12-03: [`archive/modes_20261203/`](archive/modes_20261203/README.md) (what moved, why `cad_fit.py` and `connectors.py` stayed, how to restore). `sticker` mode is archived since 2026-11-10 (`archive/sticker_mode_20261110/`). `--connector NAME [NAME ...]` picks several cables in turn (names of `config/cables.yaml`); head finds each cable by its sticker COLOUR.

## Layout
```
housing_grasp/        pure NumPy/SciPy library, no ROS
  cloud.py            depth -> cloud: edge filter, voxel grid, outlier removal
  scan.py             fuse views from predefined poses into one dense cloud (ICP optional, off by default; reports calibration consistency)
  connectors.py       registry of config/connectors.yaml: kept only because cad_fit.py imports it
  cad_fit.py          kept for head mode: close_view_pose (the 3 close views) and backproject (depth -> points). Its CAD-fit functions are unused (cad mode is archived)
  cables.py           config/cables.yaml: sticker colour per cable, close views, jaw side and depth of head mode
  cloud_overlay.py    the picture of a plan on the close camera view (cloud_plots.py: scan / plan point-cloud pictures; pads.py: finger pad corners + projection)
  motion_profile.py   quintic joint / path profiles (smooth, zero velocity and acceleration at the ends)
  color_marker.py            marker mask, marker point cloud, table RANSAC, DBSCAN, marker clusters, housing footprint from the colour image
  color_marker_report.py     plots of the colour-marker stages
  gripper.py          gripper self-scan (finger size, jaw gap vs position) and grasp_held()
  config.py           loads config/grasp.yaml, refuses unmeasured (null) values
ros2_iface/           grasp_node.py (services), arm.py (motion), robot_ros.py (HW7 hardware layer), pipeline.py (run orchestration, no ROS, tested with fakes),
                      run_pipeline.py (thin runner wiring ROS into it + data collection),
                      export_evidence.py, record.py, smoke_test.py, go_home.py, open_gripper.py, launch/, grasp.rviz, grasp_clouds.rviz
config/grasp.yaml     all parameters; sources of measured values are commented
config/cables.yaml    head mode: sticker colour per cable (usb_a green, aux pink, power blue), the 3 close views, the jaw side, the crib top height and the fingertip clearance above it
config/camera_color.yaml  D405 white balance AUTO, set explicitly (run_ros.sh loads it; a fixed value broke the colours on 2026-12-06, see the file)
config/connectors.yaml  kept only for cad_fit.py / connectors.py (cad mode is archived)
tools/                cloud_overlay.py (rebuild the head-mode pictures of a saved pick folder), scan_observability.py, check_scan_poses.py
tests/                pytest, synthetic data (geometry only, not hardware evidence)
archive/              the old depth-based pipeline, the sticker mode, and the other modes archived 2026-12-03 (+ snapshot_before_archiving_modes_20261203.tar.gz = the whole folder as it was)
logs/                 runtime logs of the stack (not in git)
(node scratch output goes to ../../Media/Grasp/work/{scans,runs}, not in git; the record of a run is its folder in ../../Media/Grasp/)
```

## Run on the robot (ROS 2 Humble, e-stop in reach)
Every terminal starts with the same two lines (identical DDS settings everywhere, mixed settings = silent failures):
```bash
cd ~/Documents/GitHub/VBRM_insertion/insertion_task/Code/Grasp
source ros_env.sh
```
**Terminal 1: everything (stack + views).** Ctrl-C stops it all.
```bash
./run_ros.sh dry_run:=false          # arm link check (sudo only if the USB link is not up), arm driver, D405 camera (point cloud on), MoveIt, grasp node, and TWO RViz windows
./run_ros.sh                          # same but dry run: every motion is only checked, nothing moves
```
The two RViz windows: `grasp.rviz` (robot model + camera image display) and `grasp_clouds.rviz` (fused scan, marker cloud, cleaned scene, segmented head, grasp markers). Add `rviz:=false` for no RViz.

**Terminal 2: live camera view.**
```bash
ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw
# depth instead: /camera/camera/aligned_depth_to_color/image_raw   (or pick a topic in the drop-down)
```
**Terminal 3 (only if you closed them): the RViz windows on their own** (QT_QPA_PLATFORM=xcb because RViz crashes under Wayland on this machine).
```bash
QT_QPA_PLATFORM=xcb rviz2 -d ros2_iface/grasp.rviz           # robot + camera image
QT_QPA_PLATFORM=xcb rviz2 -d ros2_iface/grasp_clouds.rviz    # point clouds and grasp markers
```
**Terminal 4: run the pipeline** (needs terminal 1 up and the arm near home). With full data collection (video, joint trajectory, logs, scan, plots into `Media/Grasp/<run>/`):
```bash
python3 ros2_iface/smoke_test.py            # first: joints, TF, action servers, camera, IK (never moves)
python3 ros2_iface/run_pipeline.py $PWD/../../Media/Grasp/run_$(date +%Y%m%d_%H%M%S)_mytest --grasp
python3 ros2_iface/run_pipeline.py RUN_DIR                         # no --grasp: perception only, computes the grasp, never moves to it
python3 ros2_iface/run_pipeline.py RUN_DIR --grasp --skip-scan     # reuse the last scan (saves ~2.5 min)
./run_grasp.sh --grasp head usb_a aux power              # the short way: run folder made for you, the cables in this order, each in its own sub-folder
python3 ros2_iface/export_evidence.py RUN_DIR                            # afterwards: point clouds (PLY), perception overlays, annotated video
```
Several cables (`--connector A B ...`): each gets its own sub-folder `NN_name/` and a `summary.json`; each cable is found by its predefined spot, so no hints.yaml`). After a cable that was picked up, `--between pause` (default) asks you to take it and press Enter before the gripper opens, `release` opens at once (the cable drops), `stop` ends the run. A cable that could not be planned does not block the next; a failed execute stops the run. Exit status 0 only if every cable was planned (picked with `--grasp`). Details: PIPELINE.md.

Every run (and every cable of a multi-cable run) starts by sending the arm home with `/grasp/home`, wherever it is, then verifies it is within 2 deg or the run stops (a node in dry run cannot move: restart with `dry_run:=false`) and the gripper is fully open (`/grasp/open_gripper`; a dry run only reports). The runner does: home -> 7-pose colour scan (recorded joint poses) -> merge/ICP/voxel 0.8 mm -> table RANSAC + DBSCAN -> colour marker (coarse target) -> camera over it -> grasp computation -> [with --grasp] `allow_grasp` + execute (open, descend, close, lift, hold check).
Without the runner, the same steps are services: `ros2 service call /grasp/<name> std_srvs/srv/Trigger` with `home, open_gripper, scan, color_target, color_scan, color_grasp, allow_grasp, execute, hold_check, scan_gripper`.
`execute` only checks the motion until `/grasp/allow_grasp` has been called AND the node runs with `dry_run:=false`. Finger-collision and optimizer limits are OFF in `config/grasp.yaml` by user decision (2026-11-07): nothing stops a grasp next to an obstacle.
Other tools: keyboard jog of the arm `Code/Teleop/run.sh` (do not run it while the pipeline moves the arm); calibration scans / hand-eye / intrinsics `Code/Calibration/`; `python3 ros2_iface/go_home.py` joint move to home; `python3 ros2_iface/open_gripper.py`.

## Archived modes (2026-12-03)
The descriptions of the `head` grid search, `model`, `strip`, `cad` and `cloud` modes were here; they are in `archive/modes_20261203/README.md` and in PIPELINE.md (marked archived). Head mode today: PIPELINE.md 5.0.
  Limit: marker data alone cannot say which sticker edge the jaws should close along. `color_marker.jaw_edge: long` is a CONVENTION (the sticker's long edge lies across the head, true on the current head); the black footprint is what measures it in the other modes. If a head is stickered the other way round, set `jaw_edge: short` (the other edge is also in the candidate list, ranked lower).
User observation 2026-11-10 (not measured): in the first head-mode run on the arm the pads were on the wider faces (see `Media/Grasp/Older_runs/all/run_20261110_133718_head_mode_grid_search_autonomous_rerun/README.md` section E).
Why the pads touch the narrow side faces: the approach is straight down, so the jaws close horizontally across the head's narrow dimension seen from above. The sticker (top wide face) is the approach face; the bottom wide face rests in the slot and cannot be reached from above. Pads on the wide faces would need a SIDE approach, which none of the modes has.
Both ran on the arm on 2026-11-10 (head: 4 runs, cloud: 1 run, n = 1 each). Details: `../../Media/Grasp/Older_runs/all/run_20261107_image_mode_offline_validation/`.

## How a grasp reaches the robot (any algorithm)
```
grasp algorithm (analytic housing_grasp, learned net, anything)
   -> TCP pose T_BG in base_link (z = approach, y = jaw axis) + opening width
   -> grasp node _run(): gate (rigid pose, width, workspace, above table floor)
        -> arm.plan_chain: IK pre-grasp (near current joints) + MoveIt straight lines down / lift, all checked BEFORE moving
        -> arm.approach: joint move to pre-grasp, line down  -> /joint_trajectory_controller/follow_joint_trajectory
        -> arm.grip_to: ramp close, stop on finger lag       -> /gen3_lite_2f_gripper_controller/gripper_cmd
        -> held check -> arm.retreat (line up)
```
MoveIt only answers `/compute_ik` and `/compute_cartesian_path`. Trajectories go to the controller directly (like HW7),
because the stock MoveIt config names the controller `gen3_lite_joint_trajectory_controller` while the driver runs
`joint_trajectory_controller`: MoveIt execute cannot work here, and its timeout aborted the old picks (error -6).
No collision checking now (same as HW7). Guards: TCP table floor (`scan.table_z_m` - 5 mm), joint-jump checks, `max_joint_dev_deg`.

External (learned) algorithm: publish once, then call the service. Same gate and motion as the analytic path.
```bash
ros2 topic pub --once --qos-durability transient_local /grasp/proposal std_msgs/msg/String \
  '{data: "{\"T_BG\": [[1,0,0,0.4],[0,-1,0,0],[0,0,-1,0.0],[0,0,0,1]], \"open_width_m\": 0.04, \"source\": \"mynet\"}"}'
ros2 service call /grasp/execute_proposal std_srvs/srv/Trigger
```
Start every motion service from the home pose (HW7 `scan_joints.json` "config 2"): scan poses keep the tool orientation they start with.
Scan poses: `scan.views` in `config/grasp.yaml` (x, y, camera height). Dry run reports which of them MoveIt can plan.
Tests: `python3 -m pytest tests -q`.

## Status (2026-11-07)
Run on the real arm, stage by stage through `run_pipeline.py`: 7-pose colour scan (recorded joint poses) (merge, ICP, voxel 0.8 mm), table RANSAC + DBSCAN, colour marker target (reproducible to ~1 mm between three scans), camera over it, green-sticker grasp, execute.
ONE grasp (n = 1) on one head (USB-A in a panel slot, sticker on top): the wrist-camera video shows the connector lifted out of the panel between the fingertips; the finger-position check wrongly said "empty" (thin object, HW7 docs 3.7), user confirmed it worked. Evidence: [`../../Media/Grasp/Older_runs/all/run_20261107_142037_green_sticker_grasp`](../../Media/Grasp/Older_runs/all/run_20261107_142037_green_sticker_grasp/).
NOT verified: the wrist-camera hold check on a live held object (the camera dropped off USB right after), `/grasp/pick` as one service call, repeatability (n >= 10), other heads / placements. The finger-collision check and the optimizer limits were switched off by user decision, so nothing in the software stops a grasp next to an obstacle.
The merged cloud smears the head (views disagree by 5-15 mm): only the marker CENTROID of the merged scan is used; the grasp comes from one close frame. Depth on the glossy black head is unreliable (streaks), which is why its housing is measured from the colour image.
