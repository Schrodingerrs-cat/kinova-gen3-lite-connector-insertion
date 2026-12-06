"""IBVS baseline in the sim: per-episode outcome. Usage: run_ibvs.py N SEED0 OUT [WIRE]   (clearances from VBRM_CLEARANCES)"""
import sys, os, json, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ibvs_env as E, ibvs_ctrl as C
n, s0, out = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3]; wire = sys.argv[4] if len(sys.argv) > 4 else None
env = E.IBVSEnv(seed=0); rows = []
for i in range(n):
    o = env.reset(wire=wire, seed=s0 + i); ctrl = C.IBVS(env.wire, env.seat_side[env.wire], env.plug_u_nominal(env.wire), speed=float(os.environ.get("VBRM_SPEED", "0.03"))); settle = 0; done = False
    while not done:
        o, rew, done, info = env.step(ctrl.act(o) / E.VMAX)
        if ctrl.done or ctrl.failed:
            settle += 1
            if settle >= 25: break
    rows.append(dict(seed=s0 + i, wire=env.wire, clr=env.clr, success=bool(info["success"]), engaged=bool(ctrl.engaged), stage=ctrl.stage, failed=ctrl.failed, steps=env.t,
                     depth_mm=float(info["depth_mm"]), lat_mm=float(info["lat_mm"]), ang=float(info["ang"]), timeout=bool(info["timeout"])))
    print(rows[-1], flush=True)
os.makedirs(out, exist_ok=True); json.dump(rows, open(f"{out}/ibvs_{s0}.json", "w"))
print("SUCCESS", sum(r["success"] for r in rows), "/", n, "engaged", sum(r["engaged"] for r in rows), flush=True)
