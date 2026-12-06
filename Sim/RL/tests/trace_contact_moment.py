"""Step the teacher until the plug tip enters the wall plane, then print every contact with plug each step. Usage: trace_contact_moment.py seed conn"""
import sys, os, numpy as np, mujoco
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import env
e = env.InsertEnv(seed=0); e.reset(conn=sys.argv[2], seed=int(sys.argv[1])); m, d = e.m, e.d
nm = lambda g: (m.geom(g).name or f"g{g}") + "@" + m.body(m.geom_bodyid[g]).name
plug = m.body("plug").id; f6 = np.zeros(6); n = 0; shown = False
print("plug mass", round(float(m.body_mass[plug]), 4), "inertia", m.body_inertia[plug].round(8))
for k in range(200):
    tip, ang, roll = e.tip_in_socket()
    if tip[1] > -0.004 or n > 0:
        n += 1
        pairs = []
        for i in range(d.ncon):
            c = d.contact[i]
            if m.geom_bodyid[c.geom1] == plug or m.geom_bodyid[c.geom2] == plug:
                mujoco.mj_contactForce(m, d, i, f6)
                if not shown:
                    S = e.socket_frame(); Si = np.linalg.inv(S); g1, g2 = c.geom1, c.geom2
                    cap = g1 if m.geom_type[g1] == 3 else g2; box = g2 if cap == g1 else g1
                    ax = d.geom_xmat[cap].reshape(3, 3)[:, 2]; hl = m.geom_size[cap][1]
                    ends = [Si @ np.r_[d.geom_xpos[cap] + s * hl * ax, 1] for s in (-1, 1)]
                    fromto = np.zeros(6); dist = mujoco.mj_geomDistance(m, d, cap, box, 0.05, fromto)
                    print("   capsule axis in socket frame", (Si[:3, :3] @ ax).round(3), "end centres mm", [(x[:3] * 1e3).round(2).tolist() for x in ends], "radius mm", round(m.geom_size[cap][0] * 1e3, 2))
                    print("   geomDistance cap-box mm", round(dist * 1e3, 3), "nearest pts socket-frame mm", (Si[:3, :3] @ fromto[:3] + Si[:3, 3] * 0).round(4) * 1e3 if False else [(Si @ np.r_[fromto[:3], 1])[:3].round(5) * 1e3, (Si @ np.r_[fromto[3:], 1])[:3].round(5) * 1e3])
                    print("   box centre mm", (Si @ np.r_[d.geom_xpos[box], 1])[:3].round(5) * 1e3, "half mm", (m.geom_size[box] * 1e3).round(2), "box rot in socket frame", (Si[:3, :3] @ d.geom_xmat[box].reshape(3, 3)).round(3).tolist())
                pairs.append((nm(c.geom1), nm(c.geom2), round(c.dist * 1e3, 2), round(float(f6[0]), 2)))
        shown = shown or bool(pairs)
        print(k, "tip_mm", (tip * 1e3).round(2), "ang", round(ang, 1), "contacts(g1,g2,dist_mm,Fn)", pairs[:5], flush=True)
        if n > 14: break
    o, r, done, info = e.step(e.teacher())
    if done: break
