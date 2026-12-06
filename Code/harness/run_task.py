#!/usr/bin/env python3
"""Per cable: grasp pipeline (scan + grasp) -> IBVS insert of that cable -> home -> next cable. Retries, persistent state, resume.
python3 harness/run_task.py [--wire NAME ...] [--live] [--resume RUN_DIR]
Default is dry: perception + plans only, nothing grips, no IBVS motion. Needs Grasp/run_ros.sh (dry_run:=false for --live)."""
import argparse
import os
import pathlib
import subprocess
import sys
import time

import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from core import InOrder, Policy, Task, Wire  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", type=pathlib.Path, default=HERE / "config.yaml")
    ap.add_argument("--wire", nargs="+", help="subset of the configured wires, in this order")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--no-ui", action="store_true", help="no window and no overlay videos")
    ap.add_argument("--resume", type=pathlib.Path, help="run folder to continue; finished wires are skipped")
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    names = a.wire or cfg["wires"]
    unknown = [n for n in names if n not in cfg["wire_of"]]
    if unknown:
        sys.exit("unknown wire(s) %s, configured: %s" % (unknown, sorted(cfg["wire_of"])))
    wires = [Wire(n) for n in names]
    run_dir = a.resume or HERE.parents[1] / "Media" / "Task" / time.strftime("run_%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "config.yaml").write_text(yaml.safe_dump(cfg))
    policy = Policy(dict(pick=cfg["pick"]["max_attempts"], insert=cfg["insert"]["max_attempts"]),
                    max_consecutive_wire_failures=cfg["max_consecutive_wire_failures"], absent_after=cfg["absent_after"], **cfg["retry"])
    from stages import RosBackend      # ROS only needed here
    ui = None if a.no_ui else subprocess.Popen([sys.executable, str(HERE / "ui.py"), str(run_dir)])      # one window + videos for the whole run
    try:
        ok = Task(wires, RosBackend(cfg, a.live), run_dir, policy, rng=None if cfg.get("random_order", True) else InOrder).run(resume=bool(a.resume))
    finally:
        if ui:
            end = time.time() + 15          # ui sees the final state, holds it 3 s, closes the videos
            while ui.poll() is None and time.time() < end:
                time.sleep(0.3)
            ui.poll() is None and ui.terminate()
    sys.stdout.flush()
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
