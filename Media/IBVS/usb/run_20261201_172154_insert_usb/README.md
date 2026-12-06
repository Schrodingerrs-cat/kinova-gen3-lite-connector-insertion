# Insertion servo run: 2026-12-01T17:22:03

Outcome: **REACHED_SEATED_VIEW** marker minus seated reference (centre px, side px): ([-2.7, -5.9], -0.2); no seating sensor, not a verified insertion

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_172154_insert_usb --speed 0.03`
- Wire: usb, mode: continuous
- Code: {'commit': '587c744', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
