"""Where the plug tip is, in the camera frame (mm), from one aligned depth frame at the post-grasp pose.
The gripper and plug are the only things much closer than the board: take that blob (the one reaching the bottom of the frame), its top rows are the tip."""
import cv2
import numpy as np


def plug_tip(depth_mm, K, near=235.0, min_area=1500):
    """depth_mm: HxW array in mm (0 = no value), K: 3x3 colour intrinsics. Returns dict(x, y, z) in mm (x right, y down, z out of the camera) and the pixel (u, v), or None."""
    dep = np.asarray(depth_mm, np.float32)
    mask = ((dep > 0) & (dep < near)).astype(np.uint8)
    mask[:300], mask[:, :330], mask[:, 640:] = 0, 0, 0              # lower middle of the 848 x 480 frame
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
    best = None
    for i in range(1, n):
        if stats[i, 4] < min_area:
            continue
        ys, xs = np.nonzero(lab == i)
        if best is None or ys.max() > best[0].max():
            best = (ys, xs)
    if best is None:
        return None
    ys, xs = best
    top = ys < ys.min() + 10
    u, v, z = float(xs[top].mean()), float(ys[top].mean()), float(np.median(dep[ys[top], xs[top]]))
    f = (K[0, 0] + K[1, 1]) / 2
    return dict(x=(u - K[0, 2]) / f * z, y=(v - K[1, 2]) / f * z, z=z, u=u, v=v)


def shift_goal(goal, tip, tip0, K, L):
    """Move a marker goal (dict c=[u, v], side) for a plug that sits differently from the one the goal was taught with.
    The tip must end at the same place relative to the marker, so the camera target moves by (tip0 - tip) and the marker target by (tip - tip0) in the camera frame."""
    f = (K[0, 0] + K[1, 1]) / 2
    Zm = f * L / goal["side"] * 1e3                                  # marker distance at the goal, mm
    dx, dy = tip["x"] - tip0["x"], tip["y"] - tip0["y"]
    dz = tip["z"] - tip0["z"] if "z" in tip0 else 0.0                # no taught out value: leave the depth alone
    Zn = Zm + dz
    return dict(c=[goal["c"][0] + f * dx / Zm, goal["c"][1] + f * dy / Zm], side=f * L * 1e3 / Zn)
