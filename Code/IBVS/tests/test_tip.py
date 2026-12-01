"""Plug tip from a depth frame, and the goal shift for a different grasp."""
import pathlib
import sys

import cv2
import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ibvs.tip import plug_tip, shift_goal  # noqa: E402

K = np.array([[435., 0, 424.], [0, 435., 240.], [0, 0, 1.]])


def scene(tip_z=130.0, tip_v=400, tip_u=455):
    dep = np.full((480, 848), 290.0, np.float32)                    # board
    pts = np.array([[tip_u, tip_v], [tip_u + 90, 480], [tip_u - 90, 480]], np.int32)
    cv2.fillPoly(dep, [pts], tip_z)                                  # gripper and plug: a triangle to the bottom of the frame
    return dep


def test_tip_position_and_depth():
    t = plug_tip(scene(), K)
    assert t["z"] == pytest.approx(130, abs=1) and abs(t["v"] - 403) < 6 and abs(t["u"] - 455) < 6
    assert t["x"] == pytest.approx((455 - 424) / 435 * 130, abs=2.5)


def test_tip_further_out_reads_larger_z():
    assert plug_tip(scene(150), K)["z"] - plug_tip(scene(125), K)["z"] == pytest.approx(25, abs=1)


def test_no_near_object():
    assert plug_tip(np.full((480, 848), 290.0, np.float32), K) is None


def test_goal_shift_for_a_plug_that_sticks_out_more():
    goal = dict(c=[457.0, 252.0], side=103.0)
    t0, t = dict(x=10, y=45, z=120), dict(x=10, y=45, z=140)        # 20 mm further out
    g = shift_goal(goal, t, t0, K, 0.030)
    assert g["side"] < goal["side"]                                  # the camera must stay further back: smaller marker
    assert 435 * 30 / g["side"] - 435 * 30 / goal["side"] == pytest.approx(20, abs=0.1)
    assert g["c"] == pytest.approx(goal["c"], abs=0.01)


def test_goal_shift_lateral_and_vertical():
    goal = dict(c=[457.0, 252.0], side=103.0)
    g = shift_goal(goal, dict(x=14, y=43, z=120), dict(x=10, y=45, z=120), K, 0.030)
    assert g["c"][0] > 457 and g["c"][1] < 252 and g["side"] == pytest.approx(103, abs=0.01)


@pytest.mark.parametrize("name,low,high", [("aux_1_*", 118, 132), ("power1_*", 138, 150), ("usb_grip1_*", 116, 128)])
def test_real_captures(name, low, high):
    found = sorted((ROOT.parents[1] / "Media" / "IBVS" / "poses").glob(name + "/depth_mm.png"))
    if not found:
        pytest.skip("captures not in this checkout")
    t = plug_tip(cv2.imread(str(found[0]), cv2.IMREAD_UNCHANGED), K)
    assert t is not None and low <= t["z"] <= high
