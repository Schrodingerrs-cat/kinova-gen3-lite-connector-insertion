# Insertion servo run: 2026-12-01T19:21:03

Outcome: **STOPPED** wall giving way: the tool advanced 9.9 mm but the marker only got 3.9 mm closer (plug pushing the board or sliding on it)

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_192058_insert_usb --speed 0.03`
- Wire: usb, mode: continuous
- Code: {'commit': 'dea796d', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
