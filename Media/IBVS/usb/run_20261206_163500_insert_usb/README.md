# Insertion servo run: 2026-12-06T16:35:51

Outcome: **STOPPED** marker 12 lost: no colour frames on /camera/camera/color/image_raw within 2 s (camera running?)

- Command: `ros2_iface/insert_servo.py --wire usb --out /home/aryans-cat/Documents/GitHub/VBRM_insertion/insertion_task/Media/IBVS/usb/run_20261206_163500_insert_usb`
- Wire: usb, mode: continuous
- Code: {'commit': '7aaf1d2', 'uncommitted_files_in_IBVS': ['M Code/IBVS/run_insert.sh']}
- Not a verified insertion: the servo only brings the plug to the socket entrance; no seating sensor was used.
- Files: config.json (everything this run used), trajectory.csv (every observation), metrics.json, controller.log (console), screenshots/, videos/servo.mp4 (green = marker, red = goal), plots/.
