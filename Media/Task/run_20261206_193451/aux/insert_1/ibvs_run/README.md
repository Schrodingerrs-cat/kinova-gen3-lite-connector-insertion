# Insertion servo run: 2026-12-06T19:38:18

Outcome: **REACHED_SEATED_VIEW** marker minus seated reference (centre px, side px): ([-15.7, 15.9], -0.2); no seating sensor, not a verified insertion

- Command: `ros2_iface/insert_servo.py --wire aux --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/aux/run_20261206_193800_insert_aux`
- Wire: aux, mode: continuous
- Code: {'commit': 'd0ead43', 'uncommitted_files_in_IBVS': ['M Code/IBVS/ibvs/alignment.py', ' M Code/IBVS/ros2_iface/go_to_pose.py']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
