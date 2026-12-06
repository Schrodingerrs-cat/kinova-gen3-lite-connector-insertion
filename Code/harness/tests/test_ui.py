import csv
import pathlib
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import ui  # noqa: E402

MEDIA = ui.CODE.parent / "Media"
FRAMES = sorted(MEDIA.glob("IBVS/**/run_*_insert_*/screenshots/last.png"))


def ctx(**kw):
    c = dict(cables=ui.load_cables(), cable="power", phase="pick", attempt=1, status="[ 12.3 s] color_scan -> OK: cable at [277, -15] mm", ibvs=None,
             joints=np.array([3.0, -3.1, 93.4, -88.5, -87.7, -82.6]), grip=0.0, tool=[0.3, 0.0, 0.2],
             trail=[[0.2 + 0.002 * i, 0.001 * i, 0.2] for i in range(100)], log=["[20:30:37] usb_a pick #1 -> OK", "[20:31:01] usb_a insert #1 -> OK"], final=None)
    c.update(kw)
    return c


@pytest.mark.skipif(not FRAMES, reason="no saved IBVS frame")
def test_dashboard_renders_and_reads_a_real_ibvs_row():
    frame = cv2.imread(str(FRAMES[-1]))
    row = list(csv.DictReader(open(FRAMES[-1].parents[1] / "trajectory.csv")))[-1]
    ov = ui.camera_view(frame, ctx(phase="insert", ibvs=row))
    db = ui.dashboard(ov, ctx(phase="insert", ibvs=row))
    assert ov.shape == frame.shape and db.shape == (frame.shape[0] + ui.LOG_H, frame.shape[1] + ui.SIDE_W, 3)
    assert np.abs(ov.astype(int) - frame).sum() > 0          # overlay drew something
    out = pathlib.Path("/tmp/claude-1000/s/180782578930/scratchpad")
    if out.exists():
        cv2.imwrite(str(out / "dashboard_insert.png"), db)
        cv2.imwrite(str(out / "dashboard_pick.png"), ui.dashboard(ui.camera_view(frame, ctx()), ctx()))


def test_missing_robot_data_does_not_crash():
    ui.dashboard(ui.camera_view(np.zeros((480, 848, 3), np.uint8), ctx(joints=None, grip=None, tool=None, trail=[], final="COMPLETE")), ctx(joints=None, grip=None, tool=None, trail=[]))
