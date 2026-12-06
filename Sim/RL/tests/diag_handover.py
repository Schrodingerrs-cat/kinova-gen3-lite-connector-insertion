"""Where does IBVS leave the plug when it reaches the push stage? True lateral offset to the socket axis, per wire, with all errors (kappa 1) and with none (kappa 0). Usage: diag_handover.py N"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ibvs_env as E, ibvs_ctrl as C
N = int(sys.argv[1]); env = E.IBVSEnv(seed=0)
for kappa in (0.0, 1.0):
    out = {w: [] for w in E.WIRES}
    for s in range(N):
        o = env.reset(seed=900000 + s, clearance=0.002, kappa=kappa); w = env.wire; ctrl = C.IBVS(w, env.seat_side[w], env.plug_u_nominal(w)); done = False
        while not done and ctrl.stage != "push" and not ctrl.failed and env.t < 700: o, r, done, info = env.step(ctrl.act(o) / E.VMAX)
        if ctrl.stage != "push": out[w].append((np.nan, np.nan, np.nan)); continue
        tip, ang = env.tip_in_socket(); out[w].append((tip[0] * 1e3, tip[2] * 1e3, tip[1] * 1e3))
    for w, v in out.items():
        a = np.array(v); ok = ~np.isnan(a[:, 0]); a = a[ok]
        if not len(a): print("kappa", kappa, w, "never reached push"); continue
        lat = np.hypot(a[:, 0], a[:, 1]); print("kappa %.0f %-6s n %d/%d | lateral to socket axis mm median %.2f p10 %.2f p90 %.2f | mean offset x %.2f z %.2f | stand-off depth mm median %.1f" % (kappa, w, len(a), len(v), np.median(lat), np.percentile(lat, 10), np.percentile(lat, 90), a[:, 0].mean(), a[:, 1].mean(), np.median(a[:, 2])))
