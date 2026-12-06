"""Trace one IBVS episode: stage, marker, command, tool motion. Usage: trace_ibvs.py SEED [WIRE]"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ibvs_env as E, ibvs_ctrl as C
seed = int(sys.argv[1]); wire = sys.argv[2] if len(sys.argv) > 2 and sys.argv[2] != "auto" else None
env = E.IBVSEnv(seed=0); o = env.reset(wire=wire, seed=seed); ctrl = C.IBVS(env.wire, env.seat_side[env.wire], env.plug_u_nominal(env.wire)); print("wire", env.wire, "clr", env.clr, "valid", o["valid"])
tool0 = o["tool_T"][:3, 3].copy(); k = 0; done = False
while not done and k < 400:
    cmd = ctrl.act(o); c = o["corners"]
    if k % 10 == 0 and c is not None:
        side = np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)])
        print(k, ctrl.stage, "marker c", c.mean(0).round(0), "side", round(side, 1), "cmd mm/s (cam)", (cmd * 1e3).round(1), "tool moved mm", ((o["tool_T"][:3, 3] - tool0) * 1e3).round(0), "failed", ctrl.failed, flush=True)
    elif k % 10 == 0: print(k, ctrl.stage, "marker not valid", flush=True)
    o, rew, done, info = env.step(cmd / E.VMAX); k += 1
    if ctrl.failed or ctrl.done: print("controller ended:", ctrl.failed or "done", "at", k); break
