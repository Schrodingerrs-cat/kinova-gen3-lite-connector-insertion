"""Real backend. pick = Grasp Pipeline.run_one (scan + grasp one cable). insert = IBVS run_insert.sh for the wire of THAT cable (home -> post-grasp -> servo -> push -> release -> back off).
Needs Grasp/run_ros.sh dry_run:=false (driver, camera, MoveIt, grasp node)."""
import json
import os
import pathlib
import re
import shutil
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml

import watch
from core import Backend, StageResult

CODE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CODE / "Grasp" / "ros2_iface"))
sys.path.insert(0, str(CODE / "Grasp"))
import pipeline  # noqa: E402
import run_pipeline  # noqa: E402
from housing_grasp import cables  # noqa: E402
from robot_ros import Robot  # noqa: E402

IBVS_RUNS = CODE.parent / "Media" / "IBVS"
INSERTED = ("REACHED_SEATED_VIEW", "ADVANCED_TO_DEPTH")      # IBVS outcomes where the plug went in and was released
NO_STICKER = re.compile(r"no sticker-sized colour marker|no \w+ marker pixels", re.I)      # grasp_node.color_target: nothing of the cable's colour above the table
LOST = re.compile(r"marker|tracking|visible|lost", re.I)


class RosBackend(Backend):
    def __init__(self, cfg, live):
        self.cfg, self.live = cfg, live
        self.wire_of = cfg["wire_of"]       # grasp cable name -> IBVS wire name
        self.home = (np.array(yaml.safe_load(open(CODE / "Grasp/config/grasp.yaml"))["scan"]["home_joints_deg"]) + 180) % 360 - 180
        rclpy.init()
        self.robot = Robot("harness", background=True)
        if not self.robot.wait_ready(10):
            sys.exit("no driver / controller")
        self.io = run_pipeline.RosIo(self.robot)
        self.proc = None
        self.scanned = False   # a scan of this run is in the node: later picks reuse it

    def preflight(self, wires):
        self.scanned = False   # new run: the crib may have been rearranged
        bad = []
        refs = yaml.safe_load(open(CODE / "IBVS/config/insertion_refs.yaml"))["wires"]
        loader = cables
        for w in wires:
            try:
                loader.load(w.name)
            except (KeyError, ValueError) as e:
                bad.append("cable %s: %s" % (w.name, e.args[0] if e.args else e))
            ibvs = self.wire_of.get(w.name)
            if ibvs not in refs:
                bad.append("cable %s has no IBVS wire (wire_of -> %s, known: %s)" % (w.name, ibvs, sorted(refs)))
            elif self.live and not ({"seated", "seated_mm"} & set(refs[ibvs])):
                bad.append("IBVS wire %s has no taught seated reference (insertion_refs.yaml)" % ibvs)
        return bad

    def run_stage(self, phase, wire, attempt, out, prev):
        return getattr(self, "_" + phase)(wire, attempt, out, prev)

    def _pick(self, wire, attempt, out, prev):
        opts = pipeline.Options(out, self.live, False, self.cfg["pick"]["mode"], (wire.name,))
        r = pipeline.Pipeline(opts, self.io, self.home, run_pipeline.WORK, run_pipeline.ROOT).run_one(out, wire.name, reuse=self.cfg["pick"].get("reuse_scan", True) and self.scanned and attempt == 1)
        self.scanned = (out / "metrics.json").exists() and json.loads((out / "metrics.json").read_text())["stages"].get("color_scan", {}).get("ok", False)
        if r.outcome.startswith(run_pipeline.OK_OUTCOMES):
            return StageResult(True, r.outcome, data=dict(cable=wire.name))
        if self.live and "dry run" in r.outcome:      # node not started with dry_run:=false: retrying cannot help
            return StageResult.bad("fatal", r.outcome)
        scan = json.loads((out / "metrics.json").read_text())["stages"].get("color_scan", {}) if (out / "metrics.json").exists() else {}
        if not scan.get("ok", True) and NO_STICKER.search(scan.get("message", "")):
            return StageResult.bad("absent", "no %s sticker on the table: %s" % (wire.name, scan["message"][:120]))
        kind = "perception" if r.outcome.startswith("STOPPED_BEFORE_GRASP") else "unsafe" if r.outcome.startswith("GRASP_FAILED") else "transient"
        return StageResult.bad(kind, r.outcome)

    def _insert(self, wire, attempt, out, prev):
        ibvs = self.wire_of[prev["cable"]]      # insert what the grasp reported holding
        if not self.live:
            return StageResult.good("DRY: would insert %s (grasped %s)" % (ibvs, prev["cable"]))
        ins = self.cfg["insert"]
        if ins.get("verify_hold", True):                         # wrist camera: is the plug between the fingertips? (never run IBVS with an empty gripper)
            if not self.io.call("home", 120)[0]:
                return StageResult.bad("transient", "could not go home for the hold check")
            msg = self.io.call("hold_check", 30)[1]
            (out / "hold_check.txt").write_text(msg + "\n")
            if "OBJECT IN HAND" not in msg:
                return StageResult.bad("dropped", "wrist camera: " + msg)
        before = set(IBVS_RUNS.glob("%s/run_*_insert_%s" % (ibvs, ibvs)))
        cmd = ["bash", str(CODE / "IBVS/run_insert.sh"), ibvs, "--via-home", *self.cfg["insert"].get("extra_args", [])]
        self.proc = subprocess.Popen(cmd, stdout=open(out / "ibvs.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
        end, jam = time.time() + ins["timeout_s"], False
        while self.proc.poll() is None and time.time() < end and not jam:
            time.sleep(1)
            run = sorted(set(IBVS_RUNS.glob("%s/run_*_insert_%s" % (ibvs, ibvs))) - before)
            jam = bool(run) and watch.stalled(run[-1] / "trajectory.csv", ins["stall_s"], ins["stall_mm"])
        timed_out = self.proc.poll() is None
        if timed_out:
            self.abort()
        new = sorted(set(IBVS_RUNS.glob("%s/run_*_insert_%s" % (ibvs, ibvs))) - before)
        m = json.loads((new[-1] / "metrics.json").read_text()) if new and (new[-1] / "metrics.json").exists() else {}
        if new:
            shutil.copytree(new[-1], out / "ibvs_run", dirs_exist_ok=True)      # servo.mp4, plots, trajectory, metrics of the IBVS run
        if jam:
            return StageResult.bad("transient", "IBVS jammed: distance to goal flat for %d s, stopped it (plug held at the socket?)" % ins["stall_s"])
        if timed_out:
            return StageResult.bad("transient", "IBVS timeout %d s" % ins["timeout_s"])
        outcome, text = m.get("outcome", "NO_METRICS"), "%s %s [%s -> %s]" % (m.get("outcome", "NO_METRICS"), m.get("message", ""), prev["cable"], ibvs)
        if outcome in INSERTED:
            home = self.io.call("home", 120)       # back to home before the next cable
            return StageResult.good(text + ("" if home[0] else " | home failed: " + home[1]) + " (no seating sensor: not verified)")
        if "opening the gripper" in (out / "ibvs.log").read_text():          # IBVS let go: the plug is not in the gripper any more
            return StageResult.bad("released", text + ": IBVS already released the plug, not retried")
        if outcome == "COMPLETED_AT_ENTRANCE":
            return StageResult.bad("fatal", text + ": no seated reference taught, plug not pushed in")
        return StageResult.bad("perception" if LOST.search(text) else "transient", text)

    def recover(self, wire, holding):
        if holding and self.live:
            self.io.ask("Holding %s. Take it out of the gripper, press Enter: " % wire.name)
        return self.io.call("home", 120)[0] and self.io.call("open_gripper", 60)[0]

    def abort(self):
        """Ctrl-C the whole IBVS process group (run_insert.sh and the servo under it) so the servo's own handler can release and back off."""
        self.robot.stop()
        if self.proc and self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
