import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import watch  # noqa: E402
from ui import CODE  # noqa: E402

USB = CODE.parent / "Media/IBVS/usb"
GOOD = USB / "run_20261206_164222_insert_usb/trajectory.csv"       # hand run, reached the seated view
JAM = USB / "run_20261206_160626_insert_usb/trajectory.csv"        # harness run, sat 7.3 mm short


def cut(path, upto_s, dst):
    rows = open(path).read().splitlines()
    head, body = rows[0], rows[1:]
    t = head.split(",").index("t_s")
    dst.write_text("\n".join([head] + [r for r in body if float(r.split(",")[t]) <= upto_s]))
    return dst


@pytest.mark.skipif(not (GOOD.exists() and JAM.exists()), reason="saved runs missing")
def test_good_run_never_flagged_jam_flagged_after_window(tmp_path):
    for up in range(10, 60, 5):
        assert not watch.stalled(cut(GOOD, up, tmp_path / "g.csv"), 30, 1.0)
    assert not watch.stalled(cut(JAM, 40, tmp_path / "j.csv"), 30, 1.0)       # jam began at ~25 s: window not flat yet
    assert watch.stalled(cut(JAM, 60, tmp_path / "j.csv"), 30, 1.0)


def test_missing_file_is_not_a_stall(tmp_path):
    assert not watch.stalled(tmp_path / "none.csv", 30, 1.0)
