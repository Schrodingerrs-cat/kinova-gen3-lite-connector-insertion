# Insertion servo run: 2026-12-01T17:30:35

Outcome: **STOPPED** wall giving way: the tool advanced 8.7 mm but the marker only got 3.5 mm closer (plug pushing the board or sliding on it)

- Command: `ros2_iface/insert_servo.py --wire aux --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_173031_insert_aux --speed 0.03`
- Wire: aux, mode: continuous
- Code: {'commit': '587c744', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
