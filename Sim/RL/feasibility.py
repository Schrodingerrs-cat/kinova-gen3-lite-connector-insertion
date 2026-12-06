"""Analysis only: path feasibility of the held-out starts (kinematics + robot-vs-static collision). Usage: feasibility.py ROWS_JSON OUT_JSON"""
import sys, os, json
os.environ.setdefault("VBRM_MODE", "est2")
import env as E
rows = json.load(open(sys.argv[1])); e = E.InsertEnv(seed=0); out = []
for r in rows:
    e.reset(conn=None, seed=r["seed"], obs_dr=1.0, clearance=r["clr"])
    ok, why = e.path_check()
    out.append(dict(seed=r["seed"], clr=r["clr"], conn=e.conn, row_conn=r["conn"], feasible=ok, reason=why, success=r["success"]))
    if out[-1]["conn"] != out[-1]["row_conn"]: print("MISMATCH", r["seed"], flush=True)
json.dump(out, open(sys.argv[2], "w")); print("feasible", sum(o["feasible"] for o in out), "/", len(out), flush=True)
