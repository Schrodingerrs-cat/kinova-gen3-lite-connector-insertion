"""Task orchestration: per cable pick -> insert (IBVS), retries, persistent state, resume. No ROS imports: the robot side sits behind `Backend`
(stages.py is the real one), so this logic is unit-tested with fakes (tests/test_core.py).

Failure kinds a stage reports, and what the harness does:
  perception  nothing moved that matters (plan refused, marker lost)         -> retry the phase
  transient   arm may be anywhere (timeout, motion error, IBVS gave up)      -> recover (home, gripper), retry the phase
  unsafe      cable / arm state unknown (grasp failed after closing)         -> recover, retry the phase
  fatal       retrying cannot help (bad config, dry-run node)                -> give up on the cable
  absent      pick only: the cable's sticker colour is not on the table      -> not a failure, no retry: absent after `absent_after` misses (default 1)
  dropped     insert only: wrist camera sees nothing between the fingertips   -> gripper empty: recover, pick it again (no IBVS with an empty gripper)
  released    insert only: IBVS opened the gripper but did not reach the seated view -> never retry (gripper empty, the plug is where it was let go): cable failed
The next cable is chosen at random among those not finished, or in the configured order (random_order: false); the ones not on the table end as "absent".
A failed insert is retried from home -> post-grasp (the cable is still in the gripper). The insert uses the cable the pick reported.
Too many cables failing in a row = something systemic (calibration, light, e-stop): the run stops.
"""
import json
import os
import pathlib
import random
import time
from dataclasses import dataclass, field

NEXT = dict(pick="insert", insert=None)
KINDS = ("perception", "transient", "unsafe", "fatal", "absent", "dropped", "released")
FINISHED = ("done", "failed", "absent")


@dataclass
class StageResult:
    ok: bool
    detail: str = ""
    kind: str = ""          # one of KINDS when not ok
    data: dict = field(default_factory=dict)    # handed to the next phase (pick -> insert: which cable is in the gripper)

    @classmethod
    def good(cls, detail=""):
        return cls(True, detail)

    @classmethod
    def bad(cls, kind, detail):
        assert kind in KINDS, kind
        return cls(False, detail, kind)


class InOrder:
    """rng stand-in for a fixed order: always the first cable not finished."""
    @staticmethod
    def choice(seq):
        return seq[0]


class Backend:
    """What the harness needs from the robot side."""
    def preflight(self, wires):                  # -> list of problems; empty = good to go
        return []

    def run_stage(self, phase, wire, attempt, out_dir, prev):   # prev = data of the last good stage -> StageResult
        raise NotImplementedError

    def recover(self, wire, holding):            # arm home + gripper open (operator hand-over when holding) -> bool
        raise NotImplementedError

    def abort(self):                             # stop motion now (Ctrl-C)
        pass

    def close(self):
        pass


@dataclass
class Wire:
    name: str       # cable name in Grasp/config/cables.yaml


@dataclass
class Policy:
    max_attempts: dict = field(default_factory=lambda: dict(pick=2, insert=2))
    delay_s: float = 2.0
    backoff: float = 2.0
    max_delay_s: float = 30.0
    max_consecutive_wire_failures: int = 2
    absent_after: int = 1           # misses before a cable counts as not on the table (1 = never look twice)

    def delay(self, n):          # n = failed attempts so far of this phase
        return min(self.max_delay_s, self.delay_s * self.backoff ** (n - 1))


class State:
    """state.json in the run folder, rewritten atomically after every stage so a crash loses nothing."""
    def __init__(self, path):
        self.path = pathlib.Path(path)
        self.data = json.loads(self.path.read_text()) if self.path.exists() else dict(created=time.strftime("%Y-%m-%dT%H:%M:%S"), wires={}, status="NEW")

    def wire(self, name):
        return self.data["wires"].setdefault(name, dict(status="pending", phase="pick", attempts={}, history=[], resumes=0, misses=0))

    def save(self):
        self.data["updated"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.data, indent=1))
        os.replace(tmp, self.path)


class Task:
    def __init__(self, wires, backend, run_dir, policy=None, sleep=time.sleep, log=print, rng=None):
        self.wires, self.be, self.dir, self.rng = list(wires), backend, pathlib.Path(run_dir), rng or random.Random()
        self.policy, self.sleep, self._log = policy or Policy(), sleep, log
        self.dir.mkdir(parents=True, exist_ok=True)
        self.state = State(self.dir / "state.json")

    def log(self, msg):
        line = "[%s] %s" % (time.strftime("%H:%M:%S"), msg)
        self._log(line)
        with open(self.dir / "task.log", "a") as f:
            f.write(line + "\n")

    # ---- one cable ----
    def _recover(self, w, holding):
        try:
            ok = bool(self.be.recover(w, holding))
        except Exception as e:      # a recovery that raises is a failed recovery
            self.log("recover raised %s: %s" % (type(e).__name__, e))
            ok = False
        self.log("recover (%s) -> %s" % ("holding wire" if holding else "empty gripper", "OK" if ok else "FAILED"))
        return ok

    def run_wire(self, wire):
        """Returns "done", "failed", "absent" or "stop" (arm state unknown: do not carry on)."""
        st = self.state.wire(wire.name)
        st.update(status="running", phase="pick", attempts={})
        holding, prev, phase = False, {}, "pick"
        while phase:
            n = st["attempts"][phase] = st["attempts"].get(phase, 0) + 1
            if n > self.policy.max_attempts[phase]:
                self.log("%s: %s out of attempts (%d)" % (wire.name, phase, n - 1))
                return self._give_up(wire, st, holding, "%s out of attempts" % phase)
            out = self.dir / wire.name / ("%s_%d" % (phase, n))
            out.mkdir(parents=True, exist_ok=True)
            st["phase"] = phase
            self.state.save()
            t0 = time.time()
            try:
                res = self.be.run_stage(phase, wire, n, out, prev)
            except KeyboardInterrupt:
                raise
            except Exception as e:
                res = StageResult.bad("transient", "%s: %s" % (type(e).__name__, e))
            st["history"].append(dict(phase=phase, attempt=n, ok=res.ok, kind=res.kind, detail=res.detail, seconds=round(time.time() - t0, 1)))
            self.state.save()
            self.log("%s %s #%d -> %s %s" % (wire.name, phase, n, "OK" if res.ok else "FAILED(%s)" % res.kind, res.detail))
            if res.ok:
                holding = holding or phase == "pick" and "PERCEPTION_ONLY" not in res.detail     # dry run picks nothing
                prev, phase = res.data, NEXT[phase]
                continue
            if res.kind == "absent":
                st["misses"] = st.get("misses", 0) + 1
                st["status"] = "absent" if st["misses"] >= self.policy.absent_after else "searching"
                return "absent"
            if res.kind == "dropped":
                holding, phase = False, "pick"
                if not self._recover(wire, False):
                    st["status"] = "stopped"
                    return "stop"
                continue
            if res.kind == "released":
                return self._give_up(wire, st, False, res.detail)
            if res.kind == "fatal":
                return self._give_up(wire, st, holding, res.detail)
            if res.kind in ("transient", "unsafe") and not self._recover(wire, holding):
                st["status"] = "stopped"
                return "stop"
            self.sleep(self.policy.delay(n))
        st["status"], st["phase"] = "done", "done"
        self.log("%s: DONE" % wire.name)
        return "done"

    def _give_up(self, wire, st, holding, why):
        st.update(status="failed", reason=why)
        if not self._recover(wire, holding):
            st["status"] = "stopped"
            return "stop"
        return "failed"

    # ---- all cables ----
    def run(self, resume=False):
        problems = self.be.preflight(self.wires)
        if problems:
            for p in problems:
                self.log("PREFLIGHT: " + p)
            self.state.data["status"] = "PREFLIGHT_FAILED"
            self.state.save()
            return False
        self.state.data["status"] = "RUNNING"
        streak = 0
        try:
            if resume:
                for w in self.state.data["wires"].values():
                    w["resumes"] += w["status"] == "running"     # in flight: the cable may be anywhere, so it restarts at pick (the pick homes + opens the gripper)
            while self.state.data["status"] == "RUNNING":
                todo = [w for w in self.wires if self.state.data["wires"].get(w.name, {}).get("status") not in FINISHED]
                if not todo:
                    break
                wire = self.rng.choice(todo)
                self.log("next cable: %s (random, not finished: %s)" % (wire.name, [w.name for w in todo]))
                r = self.run_wire(wire)
                self.state.save()
                if r == "absent":
                    continue
                streak = 0 if r == "done" else streak + 1
                if r == "stop" or streak >= self.policy.max_consecutive_wire_failures:
                    self.log("arm state unknown: stopping" if r == "stop" else "%d cables failed in a row: stopping (systemic problem?)" % streak)
                    self.state.data["status"] = "STOPPED"
        except KeyboardInterrupt:
            self.be.abort()
            self.state.data["status"] = "INTERRUPTED"
            self.log("interrupted: arm stopped, state saved; --resume to continue")
        finally:
            if self.state.data["status"] == "RUNNING":
                st = [self.state.data["wires"].get(w.name, {}).get("status") for w in self.wires]
                self.state.data["status"] = "COMPLETE" if "done" in st and all(x in ("done", "absent") for x in st) else "INCOMPLETE"
            self.state.save()
            self.be.close()
        self.log("run %s: %s" % (self.state.data["status"], {k: v["status"] for k, v in self.state.data["wires"].items()}))
        return self.state.data["status"] == "COMPLETE"
