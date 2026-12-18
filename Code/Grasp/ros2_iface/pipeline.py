"""Run orchestration of the grasp pipeline for one or several cables. No ROS imports: the ROS side (services, camera, recorder) is injected through `Io`,
so the sequencing is unit-tested with fakes (tests/test_pipeline.py). run_pipeline.py wires the real ROS objects.

One cable:   home check -> gripper open -> colour scan (7-pose scan -> the cable's colour cluster -> 3 close views) -> grasp plan -> [execute].
From the 2nd cable of a sequence on the 7-pose scan is not repeated: its colour clouds hold every cable (one per colour), only the 3 close views are taken.
The other modes (cad, strip, model, cloud) were archived on 2026-12-03 (archive/modes_20261203/); the full snapshot before that is archive/snapshot_before_archiving_modes_20261203.tar.gz.
Several cables (--connector A B ...): each cable gets its own sub-folder; between two cables that was picked up the operator is asked (pause),
the gripper is opened at once (release) or the run stops (stop). A cable that was NOT picked up (perception failure) does not block the next one;
a failed execute (the arm may hold the cable or be anywhere) stops the run.
"""
import argparse
import json
import pathlib
import shutil
import time
from dataclasses import dataclass, field

import numpy as np

MODES = ("head",)
BETWEEN = ("pause", "release", "stop")
TWO_STAGE = dict(head=("color_scan", "color_grasp"))   # find + close views, then plan
KIND = dict(head="color")   # folder of the saved close views in work/
HOME_TOL_DEG = 2.0   # after /grasp/home every joint must be this close to home


@dataclass(frozen=True)
class Options:
    run_dir: pathlib.Path
    grasp: bool = False
    skip_scan: bool = False
    mode: str = "head"
    connectors: tuple = ()
    between: str = "pause"


class Io:
    """What the pipeline needs from the outside world (the real one is in run_pipeline.py)."""
    def call(self, service, timeout):           # -> (ok, message); raises on timeout / missing service
        raise NotImplementedError

    def set_node_params(self, **values):        # strings only (connector)
        raise NotImplementedError

    def joints_deg(self):
        raise NotImplementedError

    def snap(self, path):                       # save the current colour image
        raise NotImplementedError

    def start_recorder(self, out_dir):          # -> object with .stop()
        raise NotImplementedError

    def ask(self, prompt):                      # operator prompt, returns when the operator answers
        raise NotImplementedError


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Grasp pipeline end to end with data collection into RUN_DIR.")
    ap.add_argument("run_dir", type=pathlib.Path)
    ap.add_argument("--grasp", action="store_true", help="execute the grasp (default: perception and planning only)")
    ap.add_argument("--skip-scan", action="store_true", help="only records which scan was last made (the colour scan always scans)")
    ap.add_argument("--mode", choices=MODES, default="head", help="head (the only mode left; the others are archived)")
    ap.add_argument("--connector", nargs="+", metavar="NAME", help="cable(s) to pick, in this order: names of config/cables.yaml (usb_a, aux, power). Each is found by its sticker colour")
    ap.add_argument("--between", choices=BETWEEN, default="pause", help="several cables: after one was picked up, ask the operator (pause), open the gripper at once (release) or stop")
    a = ap.parse_args(argv)
    if a.connector and len(set(a.connector)) != len(a.connector):
        ap.error("--connector lists a connector twice")
    return Options(a.run_dir, a.grasp, a.skip_scan, a.mode, tuple(a.connector or ()), a.between)


PATTERNS = ("runs/2*/plan.json", "scans/*/marker_cloud.npy", "color/2*/target.json")


def snapshot(work):
    """The node's output files that exist now: whatever appears later belongs to the run that is starting."""
    return frozenset(p for pat in PATTERNS for p in work.glob(pat))


def newest(work, pattern, known=frozenset()):
    """Newest file matching `pattern` that is not in `known` (the earlier runs' files)."""
    found = [p for p in work.glob(pattern) if p not in known]
    return max(found, key=lambda p: p.stat().st_mtime) if found else None


def collect(run_dir, work, code_root, opts, known, reuse=False):
    """Copy this run's scan / cad views / plan / plots / config / node log into the run folder. Files that existed before the run are never collected."""
    plan = newest(work, "runs/2*/plan.json", known)
    scan = newest(work, "scans/*/marker_cloud.npy", known)
    views = newest(work, KIND[opts.mode] + "/2*/target.json", known)
    if views is not None:
        shutil.copytree(views.parent, run_dir / (KIND[opts.mode] + "_views") / views.parent.name, dirs_exist_ok=True)
    if scan is not None:
        shutil.copytree(scan.parent, run_dir / "scan" / scan.parent.name, dirs_exist_ok=True)
        for p in (scan.parent / "plots").glob("*.png"):
            shutil.copy(p, run_dir / "plots" / ("scan_" + p.name))
    elif opts.skip_scan or reuse:
        last = newest(work, "scans/*/marker_cloud.npy")
        if last is not None:
            (run_dir / "scan_used.txt").write_text(str(last.parent) + "\n")
    if plan is not None:
        shutil.copytree(plan.parent, run_dir / "plan" / plan.parent.name, dirs_exist_ok=True)
        for p in (plan.parent / "plots").glob("*.png"):
            shutil.copy(p, run_dir / "plots" / ("plan_" + p.name))
    for src in [code_root / "config" / "grasp.yaml", code_root / "config" / "cables.yaml", code_root / "logs" / "grasp_node.log"]:
        if src.exists():
            shutil.copy(src, run_dir / ("config_" + src.name if src.suffix == ".yaml" else src.name))


@dataclass
class Result:
    name: str
    run_dir: pathlib.Path
    outcome: str = "INCOMPLETE"
    picked: bool = False        # the cable is (reported) in the gripper
    stop: bool = False          # do not go on to the next cable


@dataclass
class Pipeline:
    opts: Options
    io: Io
    home_deg: np.ndarray
    work: pathlib.Path
    code_root: pathlib.Path
    clock: callable = time.time
    sleep: callable = time.sleep
    results: list = field(default_factory=list)

    # ---- one cable ----
    def _log(self, run_dir, t0, msg):
        line = "[%6.1f s] %s" % (self.clock() - t0, msg)
        print(line, flush=True)
        with open(run_dir / "controller.log", "a") as f:
            f.write(line + "\n")

    def _call(self, run_dir, t0, metrics, name, timeout):
        t = self.clock()
        ok, msg = self.io.call(name, timeout)
        metrics["stages"][name] = dict(ok=ok, seconds=round(self.clock() - t, 1), message=msg)
        self._log(run_dir, t0, "%s -> %s: %s" % (name, "OK" if ok else "FAILED", msg))
        return ok

    def _preflight(self, call):
        """Every run, and every cable of a multi-cable run, starts with the arm sent home (wherever it is) and the gripper fully open."""
        call("home", 120)
        self.sleep(1.0)
        away = float(np.abs(np.asarray(self.io.joints_deg(), float) - self.home_deg).max())
        if away > HOME_TOL_DEG:
            raise RuntimeError("arm is still %.1f deg from home after /grasp/home: the grasp node is in dry run (restart ./run_ros.sh dry_run:=false) or the driver is down; not starting from an unknown pose" % away)
        if not call("open_gripper", 60):
            raise RuntimeError("could not open the gripper")

    def _perceive(self, call, snap, metrics, reuse):
        scan, fit = TWO_STAGE[self.opts.mode]
        if not call(scan, 300):
            raise RuntimeError(scan + " failed")
        snap("03_close_view")
        if call(fit, 300) or not (reuse and "no close view" in metrics["stages"][fit]["message"]):
            return metrics["stages"][fit]["ok"]
        self.io.set_node_params(reuse_scan="false")   # the saved scan led the close views to the wrong place (cable moved?): scan again once
        if not call(scan, 300):
            raise RuntimeError(scan + " failed")
        snap("03_close_view")
        return call(fit, 300)

    def run_one(self, run_dir, name, reuse=False):
        """reuse: the scan of an earlier cable of this sequence gives the coarse location (only the 3 close views are taken)."""
        for sub in ("screenshots", "videos", "plots"):
            (run_dir / sub).mkdir(parents=True, exist_ok=True)
        t0, known = self.clock(), snapshot(self.work)
        metrics = dict(started=time.strftime("%Y-%m-%dT%H:%M:%S"), grasp_requested=self.opts.grasp, mode=self.opts.mode, connector=name, stages={}, outcome="INCOMPLETE")
        res = Result(name or self.opts.mode, run_dir)
        call = lambda svc, timeout: self._call(run_dir, t0, metrics, svc, timeout)
        snap = lambda n: self.io.snap(run_dir / "screenshots" / (n + ".png"))
        recorder = self.io.start_recorder(run_dir)
        try:
            snap("00_start")
            self.io.set_node_params(connector=name or "", reuse_scan="true" if reuse else "false")
            self._preflight(call)
            planned = self._perceive(call, snap, metrics, reuse)
            snap("04_after_grasp_plan")
            if not planned:
                metrics["outcome"] = "STOPPED_BEFORE_GRASP: " + metrics["stages"][TWO_STAGE[self.opts.mode][1]]["message"]
            elif not self.opts.grasp:
                metrics["outcome"] = "PERCEPTION_ONLY: grasp computed, not requested"
            else:
                call("allow_grasp", 20)
                ok = call("execute", 600)
                snap("05_after_grasp")
                metrics["outcome"] = ("GRASP_REPORTED_HELD" if ok else "GRASP_FAILED") + ": " + metrics["stages"]["execute"]["message"]
                res.picked, res.stop = ok, not ok          # a failed execute leaves the arm / cable in an unknown state
        except Exception as e:                              # keep the evidence of whatever happened
            metrics["outcome"] = "ERROR: %s: %s" % (type(e).__name__, e)
            self._log(run_dir, t0, metrics["outcome"])
            res.stop = True
        finally:
            snap("99_end")
            metrics["seconds_total"] = round(self.clock() - t0, 1)
            recorder.stop()
            collect(run_dir, self.work, self.code_root, self.opts, known, reuse)
            (run_dir / "metrics.json").write_text(json.dumps(metrics, indent=1))
            self._log(run_dir, t0, "outcome: " + metrics["outcome"])
        res.outcome = metrics["outcome"]
        return res

    # ---- one or several cables ----
    def _between(self, previous, upcoming):
        """The previous cable is in the gripper and another one is next: hand it over according to --between. Returns False to stop the run."""
        print("holding %s; next: %s" % (previous.name, upcoming), flush=True)
        if self.opts.between == "stop":
            return False
        if self.opts.between == "pause":
            self.io.ask("Holding %s. Take it out of the gripper (or clear the way), then press Enter to open the gripper and continue with %s: " % (previous.name, upcoming))
        ok, msg = self.io.call("open_gripper", 60)
        print("open_gripper -> %s: %s" % ("OK" if ok else "FAILED", msg), flush=True)
        return ok

    def run(self):
        names = self.opts.connectors or (None,)
        multi = len(names) > 1
        self.opts.run_dir.mkdir(parents=True, exist_ok=True)
        for i, name in enumerate(names):
            res = self.run_one(self.opts.run_dir / ("%02d_%s" % (i + 1, name)) if multi else self.opts.run_dir, name, reuse=i > 0)
            self.results.append(res)
            if res.stop:
                break
            if res.picked and i + 1 < len(names) and not self._between(res, names[i + 1]):
                break
        if multi:
            summary = [dict(connector=r.name, folder=r.run_dir.name, outcome=r.outcome, picked=r.picked) for r in self.results]
            skipped = [n for n in names[len(self.results):]]
            (self.opts.run_dir / "summary.json").write_text(json.dumps(dict(connectors=summary, not_run=skipped, between=self.opts.between), indent=1))
        return self.results
