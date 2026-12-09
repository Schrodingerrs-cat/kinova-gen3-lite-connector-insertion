# Grasp package manifest (paths relative to this folder)

| Fig. | File |
|---|---|
| 1 setup | images/setup/ (no photo of the whole arm + fixture exists) |
| 2 frames | not drawn yet |
| 3 flowchart | figures/fig_pipeline_flowchart.png (scripts/make_figures.py flow) |
| 4 colour | figures/fig_colour_segmentation.png |
| 5 localisation | plots/point_clouds/run*_scan_cloud.png |
| 6 grasp pose | plots/grasp_overlays/, plots/point_clouds/run*_plan_cloud.png |
| 7 execution | figures/fig_execution_sequences.png; videos/run*_wrist_camera.mp4 |
| 8 accuracy | figures/fig_planning_accuracy.png; data/planning_error_per_pick.csv |
| 9 calibration | plots/calibration/ |

Other: images/scan_poses/ (the 7 recorded scan poses), images/run_screenshots/ (runs 20261206_193451 and _194305), videos/grasp_demonstration_presentation.mp4, data/pick_outcomes_20261201_to_20261206.csv, data/config_snapshot/ (settings as of the final runs).
Not copied: the 100+ MB dashboard/overlay videos, which stay under Media/Task/run_*/.
Regenerate figures: python3 reports/FinalReport/Grasp/scripts/make_figures.py colour|accuracy|sequence|flow
