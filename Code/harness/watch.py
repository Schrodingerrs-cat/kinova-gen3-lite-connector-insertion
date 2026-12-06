"""Stall watchdog for a running IBVS: distance-to-goal (trajectory.csv, to_go_mm) that stays flat for a whole window is a jam, whatever IBVS thinks.
Measured: good insertions take 5-16 s in the insertion stage; the two jams sat at 7.5 +/- 0.5 mm for 70-400 s (Media/IBVS/usb/run_20261206_*)."""
import csv


def stalled(csv_path, window_s, flat_mm, min_mm=3.0):
    """True if over the last window_s seconds to_go moved less than flat_mm and the goal is still more than min_mm away."""
    try:
        rows = [(float(r["t_s"]), float(r["to_go_mm"])) for r in csv.DictReader(open(csv_path))]
    except (OSError, KeyError, ValueError):
        return False
    if not rows or rows[-1][0] - rows[0][0] < window_s:
        return False
    recent = [d for t, d in rows if t >= rows[-1][0] - window_s]
    return rows[-1][1] > min_mm and max(recent) - min(recent) < flat_mm
