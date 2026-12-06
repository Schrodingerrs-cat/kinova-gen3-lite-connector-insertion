"""Privileged teacher on DR episodes: success rate, failure causes, contact angle. Usage: run_teacher.py N seed0"""
import sys, os, json, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import env
n, s0 = int(sys.argv[1]), int(sys.argv[2]); out = sys.argv[3] if len(sys.argv) > 3 else "results/teacher"; conn = sys.argv[4] if len(sys.argv) > 4 else None
e = env.InsertEnv(seed=0); rows = []
for i in range(n):
    o = e.reset(conn=conn, seed=s0 + i); done = False
    while not done:
        o, r, done, info = e.step(e.teacher_est(o) if os.environ.get("VBRM_TEACHER") == "est" else e.teacher())
    rows.append(dict(seed=s0 + i, conn=e.conn, clr=e.clr, reward=r, steps=e.t, **{k: (None if v is None else float(v)) for k, v in info.items()}))
    print(rows[-1], flush=True)
ok = [r["success"] for r in rows]
print("SUCCESS", sum(ok), "/", n, " by connector:", {c: f'{sum(r["success"] for r in rows if r["conn"] == c)}/{sum(r["conn"] == c for r in rows)}' for c in env.CONNS})
os.makedirs(out, exist_ok=True); json.dump(rows, open(f"{out}/teacher_{s0}.json", "w"))
