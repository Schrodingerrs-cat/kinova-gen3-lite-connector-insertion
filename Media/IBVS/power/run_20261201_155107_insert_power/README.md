# Insertion servo run: 2026-12-01T15:51:27

Outcome: **ADVANCED_TO_DEPTH** advanced 8.3 mm, taught depth 6.4 mm (no seating sensor: this is not a verified insertion)

- Command: `ros2_iface/insert_servo.py --wire power --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_155107_insert_power --speed 0.03`
- Wire: power, mode: continuous
- Code: {'commit': 'f7c8675', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
