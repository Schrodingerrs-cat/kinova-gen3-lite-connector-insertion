#!/usr/bin/env python3
"""Live view of the second (insertion-check) webcam, MJPG so the USB bandwidth is enough.
  python3 Code/IBVS/webcam_view.py [--dev /dev/video8] [--size 1280x720]      q = quit, s = save a frame to Media/IBVS/webcam/"""
import argparse, datetime, pathlib
import cv2

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--dev", default="/dev/video8")
ap.add_argument("--size", default="1280x720")
a = ap.parse_args()
w, h = (int(x) for x in a.size.split("x"))
cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, w); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h); cap.set(cv2.CAP_PROP_FPS, 30)
out = pathlib.Path(__file__).resolve().parents[2] / "Media" / "IBVS" / "webcam"
while True:
    ok, frame = cap.read()
    if not ok:
        raise SystemExit("no frames from %s" % a.dev)
    cv2.imshow("insertion webcam (q quit, s save)", frame)
    k = cv2.waitKey(1) & 0xFF
    if k == ord("q"):
        break
    if k == ord("s"):
        out.mkdir(parents=True, exist_ok=True)
        path = out / ("webcam_%s.png" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        cv2.imwrite(str(path), frame); print("saved", path, flush=True)
