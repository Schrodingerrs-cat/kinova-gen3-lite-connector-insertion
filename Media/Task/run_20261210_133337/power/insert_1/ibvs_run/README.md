# Insertion servo run: 2026-12-10T13:34:53

Outcome: **NOT_AT_SEATED_VIEW** marker minus seated reference (centre px, side px): ([6.8, -15.3], -8.3); no seating sensor, not a verified insertion

- Command: `ros2_iface/insert_servo.py --wire power --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/power/run_20261210_133440_insert_power`
- Wire: power, mode: continuous
- Code: {'commit': 'e0c5f63', 'uncommitted_files_in_IBVS': ['M Code/IBVS/README.md', ' M Code/IBVS/config/insertion_refs.yaml', ' M Code/IBVS/ros2_iface/insert_servo.py']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
