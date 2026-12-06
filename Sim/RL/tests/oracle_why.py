"""Why does the privileged scripted servo fail? Prints final depth, plug tilt vs socket axis, lateral error, drift flag per episode. Usage: oracle_why.py N CLEARANCE"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ibvs_env as E
from ibvs_ctrl import R_TC
N, clr = int(sys.argv[1]), float(sys.argv[2]); env = E.IBVSEnv(seed=0); STAND, V = -0.008, 0.03
for s in range(N):
    o = env.reset(seed=100000 + s, clearance=clr); done = False; k = 0; info = {}; a0 = env.tip_in_socket()[1]; mx = 0
    while not done and k < 900:
        tip, ang = env.tip_in_socket(); S = env.socket_frame(); lat = np.hypot(tip[0], tip[2])
        tgt = np.array([0.0, STAND if (lat > 0.0002 and tip[1] < 0.0) else env.c["depth"], 0.0]); e = tgt - tip; n = np.linalg.norm(e); v = S[:3, :3] @ e / max(n, 1e-9) * min(V, max(0.004, 3 * n))
        o, r, done, info = env.step(np.clip(((o["tool_T"][:3, :3] @ R_TC).T @ v) / E.VMAX, -1, 1)); k += 1; mx = max(mx, tip[1])
    print("%s seat %.1f mm | final depth %.1f max %.1f | lat %.2f | tilt at start %.1f deg, at end %.1f | steps %d | success %s bad %s timeout %s" % (env.wire, env.c["depth"] * 1e3, info["depth_mm"], mx * 1e3, info["lat_mm"], a0, info["ang"], k, info["success"], info["bad"], info["timeout"]), flush=True)
