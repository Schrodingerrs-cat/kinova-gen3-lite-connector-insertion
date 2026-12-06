"""At the stall of the privileged servo: which plug/board contacts exist, their force, joint load vs limit, and the arm's lag behind its command. Usage: oracle_stall.py WIRE CLEARANCE"""
import sys, os, numpy as np, mujoco
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ibvs_env as E, robot
from ibvs_ctrl import R_TC
w, clr = sys.argv[1], float(sys.argv[2]); env = E.IBVSEnv(seed=0); STAND, V = -0.008, 0.03
for seed in (100001, 100002, 100003):
    o = env.reset(wire=w, seed=seed, clearance=clr); done = False; k = 0; m, d = env.m, env.d
    while not done and k < 500:
        tip, ang = env.tip_in_socket(); S = env.socket_frame(); lat = np.hypot(tip[0], tip[2])
        tgt = np.array([0.0, STAND if (lat > 0.0002 and tip[1] < 0.0) else env.c["depth"], 0.0]); e = tgt - tip; n = np.linalg.norm(e); v = S[:3, :3] @ e / max(n, 1e-9) * min(V, max(0.004, 3 * n))
        o, r, done, info = env.step(np.clip(((o["tool_T"][:3, :3] @ R_TC).T @ v) / E.VMAX, -1, 1)); k += 1
    tip, ang = env.tip_in_socket(); f6 = np.zeros(6); tot = 0.0; names = {}
    for i in range(d.ncon):
        c = d.contact[i]; b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
        if "board" in (b1, b2) or "plug" in (b1, b2):
            mujoco.mj_contactForce(m, d, i, f6); k2 = (b1, m.geom(c.geom1).name, b2, m.geom(c.geom2).name); names[k2] = names.get(k2, 0) + abs(f6[0])
    lag = np.abs(env.q_cmd - d.qpos[:6]).max(); tq = np.abs(d.actuator_force[:6]).round(1)
    print("seed %d %s clr %.1f mm: depth %.1f / %.1f mm, lateral %.2f mm, tilt %.1f deg, steps %d | arm lag behind command %.3f rad, joint forces %s (limit %s)" % (seed, w, clr * 1e3, tip[1] * 1e3, env.c["depth"] * 1e3, np.hypot(tip[0], tip[2]) * 1e3, ang, k, lag, tq, np.round(robot.EFFORT, 1)))
    for key, f in sorted(names.items(), key=lambda x: -x[1])[:5]: print("    contact", key, "force %.2f N" % f)
