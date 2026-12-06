# Insertion servo run: 2026-12-06T16:29:21

Outcome: **STOPPED** marker 11 lost: frames arrive but marker 11 is not in them (seen ids: [12])

- Command: `ros2_iface/insert_servo.py --wire aux --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/aux/run_20261206_162831_insert_aux`
- Wire: aux, mode: continuous
- Code: {'commit': '7aaf1d2', 'uncommitted_files_in_IBVS': ['M Code/IBVS/run_insert.sh']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
