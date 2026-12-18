# Insertion servo run: 2026-12-10T13:31:49

Outcome: **NOT_AT_SEATED_VIEW** marker minus seated reference (centre px, side px): ([-2.6, -12.2], -2.5); no seating sensor, not a verified insertion

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/usb/run_20261210_133136_insert_usb`
- Wire: usb, mode: continuous
- Code: {'commit': 'e0c5f63', 'uncommitted_files_in_IBVS': ['M Code/IBVS/README.md', ' M Code/IBVS/config/insertion_refs.yaml', ' M Code/IBVS/ros2_iface/insert_servo.py']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
