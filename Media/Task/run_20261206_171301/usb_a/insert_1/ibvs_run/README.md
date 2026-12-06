# Insertion servo run: 2026-12-06T17:14:41

Outcome: **REACHED_SEATED_VIEW** marker minus seated reference (centre px, side px): ([16.0, 10.0], np.float64(-1.1)); no seating sensor, not a verified insertion

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/usb/run_20261206_171418_insert_usb`
- Wire: usb, mode: continuous
- Code: {'commit': 'b1e2f2b', 'uncommitted_files_in_IBVS': ['M Code/IBVS/config/insertion_refs.yaml', ' M Code/IBVS/ros2_iface/go_to_pose.py', ' M Code/IBVS/run_insert.sh']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
