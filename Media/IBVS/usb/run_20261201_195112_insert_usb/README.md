# Insertion servo run: 2026-12-01T19:52:00

Outcome: **REACHED_SEATED_VIEW** marker minus seated reference (centre px, side px): ([5.4, -0.2], -0.5); no seating sensor, not a verified insertion

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_195112_insert_usb --speed 0.08 --near-speed 0.015 --seated-speed 0.015`
- Wire: usb, mode: continuous
- Code: {'commit': '2933374', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
