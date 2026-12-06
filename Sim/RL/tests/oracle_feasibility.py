"""Feasibility ceiling, NOT a deployable controller: scripted servo that knows the true tip pose in the socket frame (privileged).
Align sideways at a stand-off, then push in. If this cannot reach ~90% the task/sim spec is the limit, not the learner. Usage: oracle_feasibility.py N"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ibvs_env as E
from ibvs_ctrl import R_TC
N = int(sys.argv[1]); env = E.IBVSEnv(seed=0); STAND = -0.008; V = 0.03
for clr in E.CLEARANCES:
    res = {w: [] for w in E.WIRES}; lat_end = []
    for s in range(N):
        o = env.reset(seed=100000 + s, clearance=clr); w = env.wire; done = False; k = 0; info = {}
        while not done and k < 900:
            tip, ang = env.tip_in_socket(); S = env.socket_frame()
            lat = np.hypot(tip[0], tip[2]); tgt = np.array([0.0, STAND if (lat > 0.0002 and tip[1] < 0.0) else env.c["depth"], 0.0])
            e = tgt - tip; n = np.linalg.norm(e); e_w = S[:3, :3] @ e
            v = e_w / max(n, 1e-9) * min(V, max(0.004, 3 * n)); R = o["tool_T"][:3, :3] @ R_TC
            o, r, done, info = env.step(np.clip((R.T @ v) / E.VMAX, -1, 1)); k += 1
        res[w].append(bool(info["success"])); lat_end.append(info["lat_mm"])
    allr = [x for v in res.values() for x in v]
    print("clearance %.1f mm: oracle success %d/%d | by wire %s | median final lateral %.2f mm" % (clr * 1e3, sum(allr), len(allr), {w: "%d/%d" % (sum(v), len(v)) for w, v in res.items()}, np.median(lat_end)), flush=True)
