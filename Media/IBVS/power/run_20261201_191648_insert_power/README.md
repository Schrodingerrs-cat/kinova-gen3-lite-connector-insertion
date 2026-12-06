# Insertion servo run: 2026-12-01T19:17:03

Outcome: **REACHED_SEATED_VIEW** marker minus seated reference (centre px, side px): ([-0.6, -2.9], -0.2); no seating sensor, not a verified insertion

- Command: `ros2_iface/insert_servo.py --wire power --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_191648_insert_power --speed 0.03`
- Wire: power, mode: continuous
- Code: {'commit': 'dea796d', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
