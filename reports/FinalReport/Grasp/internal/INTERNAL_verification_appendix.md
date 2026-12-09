# INTERNAL verification appendix (not for the paper)

Code root: Code/Grasp. Settings: data/config_snapshot/{cables,grasp,gripper_scan}.yaml.

| Paper section | Source |
|---|---|
| 3.2 scan, cloud filters | ros2_iface/grasp_node.py scan/color_scan; housing_grasp/scan.py view_cloud, fuse_clouds; cloud.py cloud_from_depth, voxel_downsample, remove_outliers; grasp.yaml scan/cloud |
| 3.3 colour mask, blob rule | housing_grasp/color_marker.py marker_mask, blob_filter; cables.yaml marker, search.blob_group |
| 3.4 plane, DBSCAN, target | color_marker.py ransac_plane, dbscan, analyze_scan |
| 3.5 close views | housing_grasp/cad_fit.py close_view_pose; grasp_node.py _view_plans, _capture_views; cables.yaml views |
| 3.6 view centre, averaging | grasp_node.py _view_centre, _cloud_plan, color_grasp; color_marker.py sticker_rect; cables.yaml head.average_views |
| 3.7 jaw, support height, candidates | color_marker.py sticker_candidates, support_height; cables.yaml search.jaw_yaw_deg, head.jaw_yaw_deg; grasp_node.py _grasps_from |
| 3.8 feasibility, execution | ros2_iface/arm.py ik_near, joint_limit_error, plan_chain, approach, retreat, grip_to; robot_ros.py ik, line_path; housing_grasp/motion_profile.py; grasp.yaml motion |
| 3.9 hold cues | grasp_node.py _object_in_hand, _run; housing_grasp/gripper.py; grasp.yaml hold_check |
| 2.4 calibration | data/config_snapshot/camera_calibration_values_20261119.yaml, hand_eye_20261029.json (if copied); Code/Calibration/ |
| 5 results | data/pick_outcomes_*.csv (parsed from Media/Task/run_2026120[16]_*/*/pick_*/controller.log, plan/plan.json, color_views/target.json); data/planning_error_per_pick.csv |

Method notes
- Planning error = xy distance between planned centre and the scan estimate (target.json sticker_m); the estimate is itself biased, not truth.
- Fragment criterion (rect long side < 20/10/8 mm power/aux/usb) was chosen by me for counting; not a pipeline rule.
- Stage times are from before the final arm speed-up (earlier runs). Runs after 20261206_193200 form the "final configuration" (6 picks).
- UNVERIFIED claims to check before submission: all numeric values in section 2 that quote calibration (hand-eye 4.9/8.3 mm, 0.245 px, 7 Nov scan analysis, 19/25 mm ICP comparison), the 2.1 pad measurements, TCP 0.032/0.037 m, fixture dimensions (150x51 mm, 50 mm pitch), speeds quoted in 2.1 and Eq. 15 (code now uses 37/70 deg/s; paper text and timing use the older 25/60), cost function constants in Eq. 12, the 3.8 retry-once claim, and the camera-cue thresholds in Eq. 17 (grasp.yaml hold_check). These came from earlier notes/memory in the session, not re-read from files in this pass.

Late-run window: runs 20261206_190014 .. 20261206_194305 (19 picks, 16 executed, all outcome GRASP_REPORTED_HELD in controller.log). "No grasp failed" is the user's observation (2026-12-08), not logged. Run count "12 runs from 19:00 on": folders from 190014 to 194305 (12 listed, 13 incl. 191501 variants): verify.
