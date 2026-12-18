# Insertion servo run: 2026-12-10T12:15:14

Outcome: **STOPPED** marker 12 lost: frames arrive but marker 12 is not in them (seen ids: [10, 11])

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/usb/run_20261210_121500_insert_usb`
- Wire: usb, mode: continuous
- Code: {'commit': 'e0c5f63', 'uncommitted_files_in_IBVS': ['M Code/IBVS/README.md', ' M Code/IBVS/config/insertion_refs.yaml', ' M Code/IBVS/ros2_iface/insert_servo.py']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
