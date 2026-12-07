# Insertion servo run: 2026-12-06T19:40:17

Outcome: **STOPPED** no Cartesian path from home either: stopping

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/usb/run_20261206_194001_insert_usb`
- Wire: usb, mode: continuous
- Code: {'commit': 'd0ead43', 'uncommitted_files_in_IBVS': ['M Code/IBVS/ibvs/alignment.py', ' M Code/IBVS/ros2_iface/go_to_pose.py']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
