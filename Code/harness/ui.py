#!/usr/bin/env python3
"""One window for the whole run (grasp and IBVS), plus two videos that never stop in between: RUN_DIR/overlay.mp4 (camera + overlay) and RUN_DIR/dashboard.mp4 (whole window).
Started and stopped by run_task.py. Read only: camera, joints, TF and the files the harness / pipelines already write. Sends nothing to the robot.
  python3 harness/ui.py RUN_DIR [--no-window]"""
import argparse
import csv
import json
import os
import pathlib
import signal
import sys
import time

import cv2
import numpy as np
import yaml

CODE = pathlib.Path(__file__).resolve().parents[1]
IBVS_RUNS = CODE.parent / "Media" / "IBVS"
FPS, CAM_W, CAM_H, SIDE_W, LOG_H = 15, 848, 480, 360, 130
BGR = dict(green=(0, 200, 0), pink=(200, 100, 255), blue=(255, 120, 0), red=(0, 0, 255), white=(255, 255, 255), grey=(150, 150, 150), yellow=(0, 220, 255))
DONE = ("COMPLETE", "INCOMPLETE", "STOPPED", "INTERRUPTED", "PREFLIGHT_FAILED")

try:
    DETECT = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters()).detectMarkers
except AttributeError:
    DETECT = lambda g: cv2.aruco.detectMarkers(g, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))


def text(img, s, xy, color="white", scale=0.55, bold=1, halo=False):
    if halo:                                                             # black outline: readable on the camera image
        cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), bold + 2, cv2.LINE_AA)
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, BGR[color], bold, cv2.LINE_AA)


def load_cables():
    cfg = yaml.safe_load(open(CODE / "Grasp/config/cables.yaml"))["cables"]
    return {n: dict(c["marker"], colour=c["colour"]) for n, c in cfg.items()}


def colour_blobs(bgr, cable, min_area=300):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lo, hi = cable["h"]
    ranges = [((lo, cable["s_min"], cable["v_min"]), (hi, 255, 255))] if lo <= hi else [((lo, cable["s_min"], cable["v_min"]), (179, 255, 255)), ((0, cable["s_min"], cable["v_min"]), (hi, 255, 255))]
    mask = sum(cv2.inRange(hsv, np.array(a), np.array(b)) for a, b in ranges)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c for c in cs if cv2.contourArea(c) >= min_area]


def newest_ibvs_row(since):
    """Last observation of the IBVS run that is writing now (None if no run touched its csv in the last 3 s)."""
    runs = [p for p in IBVS_RUNS.glob("*/run_*_insert_*/trajectory.csv") if p.stat().st_mtime > since]
    if not runs:
        return None
    p = max(runs, key=lambda q: q.stat().st_mtime)
    if time.time() - p.stat().st_mtime > 3:
        return None
    rows = list(csv.DictReader(open(p)))
    return rows[-1] if rows else None


def last_line(path):
    try:
        lines = [l for l in open(path, errors="ignore").read().splitlines() if l.strip()]
        return lines[-1][-110:] if lines else ""
    except OSError:
        return ""


def current(state, run_dir):
    """(cable, phase, attempt, status line) of what the harness is doing now."""
    for name, w in state.get("wires", {}).items():
        if w["status"] in ("running", "searching") and w.get("phase") in ("pick", "insert"):
            ph = w["phase"]
            n = w["attempts"].get(ph, 1)
            f = run_dir / name / ("%s_%d" % (ph, n)) / ("controller.log" if ph == "pick" else "ibvs.log")
            return name, ph, n, last_line(f)
    return None, None, 0, ""


def camera_view(frame, ctx):
    img = frame.copy()
    cable, phase, n, line = ctx["cable"], ctx["phase"], ctx["attempt"], ctx["status"]
    if phase == "pick":                                                  # what the colour localisation looks for
        for name, c in ctx["cables"].items():
            for cnt in colour_blobs(img, c):
                col = BGR.get(c["colour"], BGR["white"])
                cv2.drawContours(img, [cnt], -1, col, 2 if name != cable else 3)
                x, y, w, h = cv2.boundingRect(cnt)
                text(img, name + (" <- target" if name == cable else ""), (x, max(15, y - 6)), c["colour"], 0.5, halo=True)
    corners, ids, _ = DETECT(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    for c, i in zip(corners or [], (ids.ravel() if ids is not None else [])):
        cv2.polylines(img, [c.astype(np.int32).reshape(-1, 1, 2)], True, BGR["green"], 2)
        text(img, "id %d" % i, tuple(int(v) for v in c[0][0] + [0, -8]), "green", 0.5, halo=True)
    row = ctx["ibvs"]
    if row:                                                              # IBVS goal for the stage it is in (same numbers as its own video)
        gx, gy, h = float(row["goal_cx_px"]), float(row["goal_cy_px"]), float(row["goal_side_px"]) / 2
        cv2.rectangle(img, (int(gx - h), int(gy - h)), (int(gx + h), int(gy + h)), BGR["red"], 2)
        text(img, "IBVS %s: %s px, %.1f mm to go" % (row["stage"], row["side_px"], float(row["to_go_mm"])), (10, 52), "yellow", 0.6, halo=True)
    head = "%s | %s #%d" % (cable or "-", (phase or "idle").upper(), n) if cable else "idle"
    cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
    text(img, head + "   " + ctx["status"], (8, 21), "white", 0.6, halo=True)
    if ctx.get("final"):
        text(img, "RUN " + ctx["final"], (10, img.shape[0] - 14), "yellow", 0.8, 2, halo=True)
    return img


def trail_plot(trail, size, ax, ay, xr, yr, label):
    img = np.full((size, size, 3), 30, np.uint8)
    cv2.rectangle(img, (0, 0), (size - 1, size - 1), BGR["grey"], 1)
    px = lambda p: (int((p[ax] - xr[0]) / (xr[1] - xr[0]) * (size - 1)), int((1 - (p[ay] - yr[0]) / (yr[1] - yr[0])) * (size - 1)))
    if xr[0] <= 0 <= xr[1] and yr[0] <= 0 <= yr[1]:
        cv2.drawMarker(img, px((0, 0, 0)), BGR["grey"], cv2.MARKER_CROSS, 10, 1)
    pts = [px(p) for p in trail]
    if len(pts) > 1:
        cv2.polylines(img, [np.array(pts, np.int32).reshape(-1, 1, 2)], False, BGR["yellow"], 1)
    if pts:
        cv2.circle(img, pts[-1], 5, BGR["red"], -1)
    text(img, label, (6, 16), "white", 0.45)
    return img


def side_panel(ctx, h):
    p = np.full((h, SIDE_W, 3), 20, np.uint8)
    text(p, "ROBOT POSE", (10, 22), "yellow", 0.6)
    q = ctx["joints"]
    for i in range(6):
        y = 48 + i * 24
        text(p, "J%d" % (i + 1), (10, y + 5), "white", 0.5)
        cv2.rectangle(p, (45, y - 7), (245, y + 7), BGR["grey"], 1)
        if q is not None:
            a = (q[i] + 180) % 360 - 180
            cv2.line(p, (145, y - 7), (145, y + 7), BGR["grey"], 1)
            cv2.rectangle(p, (145, y - 5), (int(145 + a / 180 * 100), y + 5), BGR["green"], -1)
            text(p, "%7.1f" % a, (255, y + 5), "white", 0.5)
    g = ctx["grip"]
    text(p, "gripper", (10, 205), "white", 0.5)
    cv2.rectangle(p, (80, 195), (245, 209), BGR["grey"], 1)
    if g is not None:
        cv2.rectangle(p, (80, 197), (80 + int(165 * min(max(g / 0.8, 0), 1)), 207), BGR["blue"], -1)
        text(p, "%.2f" % g, (255, 207), "white", 0.5)
    t = ctx["tool"]
    text(p, "tool x %.3f  y %.3f  z %.3f m" % tuple(t) if t else "tool: no TF", (10, 232), "white", 0.5)
    trail = ctx["trail"]
    size = (SIDE_W - 30) // 2
    p[250:250 + size, 10:10 + size] = trail_plot(trail, size, 1, 0, (-0.4, 0.4), (0.0, 0.7), "top: y right, x up")
    p[250:250 + size, 20 + size:20 + 2 * size] = trail_plot(trail, size, 0, 2, (0.0, 0.7), (-0.1, 0.5), "side: x right, z up")
    return p


def dashboard(overlay, ctx):
    h = overlay.shape[0] + LOG_H
    d = np.zeros((h, overlay.shape[1] + SIDE_W, 3), np.uint8)
    d[:overlay.shape[0], :overlay.shape[1]] = overlay
    d[:, overlay.shape[1]:] = side_panel(ctx, h)
    d[overlay.shape[0]:, :overlay.shape[1]] = 15
    for i, l in enumerate(ctx["log"][-6:]):
        text(d, l[-125:], (8, overlay.shape[0] + 20 + i * 18), "white", 0.45)
    return d


def read_log(run_dir, n=6):
    try:
        return open(run_dir / "task.log").read().splitlines()[-n:]
    except OSError:
        return []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir", type=pathlib.Path)
    ap.add_argument("--no-window", action="store_true")
    a = ap.parse_args()
    show = not a.no_window and bool(os.environ.get("DISPLAY"))
    if show:                                                             # same GUI workaround as the IBVS runners
        for k in ("GTK_PATH", "GTK_EXE_PREFIX", "GTK_IM_MODULE_FILE", "GIO_MODULE_DIR", "GIO_EXTRA_MODULES", "GDK_PIXBUF_MODULEDIR", "GDK_PIXBUF_MODULE_FILE", "GTK_MODULES"):
            os.environ.pop(k, None)
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
    sys.path.insert(0, str(CODE / "Grasp" / "ros2_iface"))
    sys.path.insert(0, str(CODE / "Grasp"))
    import rclpy
    from robot_ros import BASE, TOOL, Robot
    rclpy.init()
    r = Robot("harness_ui", background=True)
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    cables, trail, t_start, seen = load_cables(), [], time.time(), None
    writers, frame, final_at = {}, None, None
    while not stop:
        t0 = time.time()
        m = r._img.get("color")
        if m is not None and m is not seen:
            seen = m
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
            frame = np.ascontiguousarray(img[:, :, ::-1] if m.encoding == "rgb8" else img)
        if frame is not None:
            try:
                state = json.loads((a.run_dir / "state.json").read_text())
            except (OSError, ValueError):
                state = {}
            try:
                tr = r.tfbuf.lookup_transform(BASE, TOOL, rclpy.time.Time()).transform.translation
                tool = [tr.x, tr.y, tr.z]
                if not trail or np.linalg.norm(np.subtract(tool, trail[-1])) > 0.003:
                    trail = (trail + [tool])[-400:]
            except Exception:
                tool = None
            cable, phase, n, line = current(state, a.run_dir)
            final = state.get("status") if state.get("status") in DONE else None
            ctx = dict(cables=cables, cable=cable, phase=phase, attempt=n, status=line, ibvs=newest_ibvs_row(t_start) if phase == "insert" else None,
                       joints=None if r.q is None else np.degrees(r.q), grip=r.grip_pos_msr, tool=tool, trail=trail, log=read_log(a.run_dir), final=final)
            ov = camera_view(frame, ctx)
            db = dashboard(ov, ctx)
            for name, im in (("overlay", ov), ("dashboard", db)):
                if name not in writers:
                    writers[name] = cv2.VideoWriter(str(a.run_dir / (name + ".mp4")), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (im.shape[1], im.shape[0]))
                writers[name].write(im)
            if show:
                cv2.imshow("harness", db)
                cv2.waitKey(1)
            if final:
                final_at = final_at or time.time()
                if time.time() - final_at > 3:
                    break
        time.sleep(max(0, 1 / FPS - (time.time() - t0)))
    for w in writers.values():
        w.release()
    os._exit(0)


if __name__ == "__main__":
    main()
