# Insertion servo run: 2026-12-01T15:38:24

Outcome: **STOPPED** marker 10 lost: frames arrive but marker 10 is not in them (seen ids: [11, 12])

- Command: `ros2_iface/insert_servo.py --wire power --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/run_20261201_153807_insert_power --speed 0.03 --teach-seated`
- Wire: power, mode: continuous
- Code: {'commit': '8a1f690', 'uncommitted_files_in_IBVS': []}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
