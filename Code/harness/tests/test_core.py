import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from core import Backend, InOrder, Policy, StageResult, Task, Wire  # noqa: E402

G, B = StageResult.good, StageResult.bad


class Fake(Backend):
    def __init__(self, script, recover_ok=True, problems=()):
        self.script, self.calls, self.recovers, self.ok, self.problems = script, [], [], recover_ok, list(problems)

    def preflight(self, wires):
        return self.problems

    def run_stage(self, phase, wire, attempt, out, prev):
        self.calls.append((wire.name, phase, attempt))
        r = self.script.get((wire.name, phase), [G()])
        r = r.pop(0) if len(r) > 1 else r[0]
        if isinstance(r, Exception):
            raise r
        return r

    def recover(self, wire, holding):
        self.recovers.append((wire.name, holding))
        return self.ok


class First:      # deterministic "random": always the first cable not finished
    @staticmethod
    def choice(seq):
        return seq[0]


def task(tmp_path, be, wires=("a", "b"), rng=First, **kw):
    return Task([Wire(n) for n in wires], be, tmp_path, Policy(delay_s=0, **kw), sleep=lambda s: None, log=lambda s: None, rng=rng)


def test_all_wires_done(tmp_path):
    be = Fake({})
    assert task(tmp_path, be).run()
    assert [c[1] for c in be.calls] == ["pick", "insert"] * 2


def test_perception_retry_without_recover(tmp_path):
    be = Fake({("a", "pick"): [B("perception", "no cable"), G()]})
    assert task(tmp_path, be, ("a",)).run()
    assert be.recovers == [] and be.calls[:2] == [("a", "pick", 1), ("a", "pick", 2)]


def test_exception_is_transient_and_recovers(tmp_path):
    be = Fake({("a", "pick"): [RuntimeError("svc"), G()]})
    assert task(tmp_path, be, ("a",)).run()
    assert be.recovers == [("a", False)]


def test_insert_failure_retries_holding(tmp_path):
    be = Fake({("a", "insert"): [B("transient", "jam"), G()]})
    assert task(tmp_path, be, ("a",)).run()
    assert [c[1] for c in be.calls] == ["pick", "insert", "insert"]
    assert be.recovers == [("a", True)]


def test_out_of_attempts_drops_wire_and_continues(tmp_path):
    be = Fake({("a", "insert"): [B("perception", "marker lost")]})
    t = task(tmp_path, be, max_consecutive_wire_failures=5)
    assert not t.run()
    assert t.state.data["wires"]["a"]["status"] == "failed" and t.state.data["wires"]["b"]["status"] == "done"
    assert be.recovers == [("a", True)]           # wire was held, so hand-over


def test_circuit_breaker(tmp_path):
    be = Fake({(n, "pick"): [B("perception", "x")] for n in "abc"})
    t = task(tmp_path, be, "abc", max_consecutive_wire_failures=2)
    t.run()
    assert t.state.data["status"] == "STOPPED" and "c" not in t.state.data["wires"]


def test_failed_recovery_stops_run(tmp_path):
    be = Fake({("a", "pick"): [B("unsafe", "grasp failed")]}, recover_ok=False)
    t = task(tmp_path, be)
    t.run()
    assert t.state.data["status"] == "STOPPED" and len(be.calls) == 1


def test_insert_gets_what_pick_grasped(tmp_path):
    seen = []
    class F(Fake):
        def run_stage(self, phase, wire, attempt, out, prev):
            seen.append((phase, dict(prev)))
            return StageResult(True, "", data={"cable": "aux"}) if phase == "pick" else G()
    assert task(tmp_path, F({}), ("a",)).run()
    assert seen == [("pick", {}), ("insert", {"cable": "aux"})]


def test_absent_cable_is_skipped_not_failed(tmp_path):
    be = Fake({("a", "pick"): [B("absent", "no sticker")]})
    t = task(tmp_path, be, "abc")
    assert t.run()
    ws = t.state.data["wires"]
    assert [ws[n]["status"] for n in "abc"] == ["absent", "done", "done"]
    assert ws["a"]["misses"] == 1 and be.recovers == []
    assert [c for c in be.calls if c[0] == "a"] == [("a", "pick", 1)]     # looked once, never retried


def test_absent_does_not_trip_breaker(tmp_path):
    be = Fake({(n, "pick"): [B("absent", "x")] for n in "ab"})
    t = task(tmp_path, be, "abc", max_consecutive_wire_failures=1)
    assert t.run()
    assert t.state.data["status"] == "COMPLETE"


def test_nothing_on_table_is_not_complete(tmp_path):
    be = Fake({(n, "pick"): [B("absent", "x")] for n in "ab"})
    assert not task(tmp_path, be, "ab").run()


def test_absent_after_two_looks_when_asked(tmp_path):
    be = Fake({("a", "pick"): [B("absent", "x"), G()]})
    t = task(tmp_path, be, "ab", absent_after=2)
    assert t.run() and t.state.data["wires"]["a"]["status"] == "done"     # missed once, found on the second look


def test_order_is_chosen_at_random_not_by_config(tmp_path):
    class Last:
        @staticmethod
        def choice(seq):
            return seq[-1]
    be = Fake({})
    task(tmp_path, be, "abc", rng=Last).run()
    assert [c[0] for c in be.calls if c[1] == "pick"] == ["c", "b", "a"]


def test_fixed_order_follows_the_list(tmp_path):
    be = Fake({})
    task(tmp_path, be, "cab", rng=InOrder).run()
    assert [c[0] for c in be.calls if c[1] == "pick"] == ["c", "a", "b"]


def test_real_random_visits_every_cable_once(tmp_path):
    be = Fake({})
    assert task(tmp_path, be, "abcde", rng=__import__("random").Random(1)).run()
    assert sorted(c[0] for c in be.calls if c[1] == "pick") == list("abcde")


def test_dropped_plug_goes_back_to_pick_without_ibvs(tmp_path):
    be = Fake({("a", "insert"): [B("dropped", "nothing between the tips"), G()]})
    assert task(tmp_path, be, ("a",)).run()
    assert [c[1] for c in be.calls] == ["pick", "insert", "pick", "insert"]
    assert be.recovers == [("a", False)]        # gripper empty: no hand-over asked


def test_released_plug_is_never_inserted_again(tmp_path):
    be = Fake({("a", "insert"): [B("released", "released, not seated")]})
    t = task(tmp_path, be, "ab", max_consecutive_wire_failures=5)
    assert not t.run()
    assert t.state.data["wires"]["a"]["status"] == "failed" and t.state.data["wires"]["b"]["status"] == "done"
    assert be.recovers == [("a", False)]                     # empty gripper: no hand-over asked
    assert [c for c in be.calls if c[0] == "a"] == [("a", "pick", 1), ("a", "insert", 1)]     # no second insert


def test_resume_skips_finished(tmp_path):
    be = Fake({("b", "pick"): [B("fatal", "bad cfg")]})
    task(tmp_path, be).run()
    be2 = Fake({})
    t = task(tmp_path, be2)
    t.state.data["wires"]["b"]["status"] = "running"
    assert t.run(resume=True)
    assert {c[0] for c in be2.calls} == {"b"}


def test_preflight_blocks(tmp_path):
    be = Fake({}, problems=["no goal"])
    assert not task(tmp_path, be).run() and be.calls == []
