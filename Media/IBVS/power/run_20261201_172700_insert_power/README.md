# Insertion servo run: 2026-12-01T17:27:08

Outcome: **STOPPED** wall giving way: the tool advanced 13.1 mm but the marker only got 5.2 mm closer (plug pushing the board or sliding on it)

- Command: `ros2_iface/insert_servo.py --wire power --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_172700_insert_power --speed 0.03`
- Wire: power, mode: continuous
- Code: {'commit': '587c744', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
