"""Why does the arm not follow commands? contacts, joint lead and actuator force at the start pose. Usage: diag_blocked.py seed"""
import sys, os, numpy as np, mujoco
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import env, robot
e = env.InsertEnv(seed=0); e.reset(seed=int(sys.argv[1])); m, d = e.m, e.d
nm = lambda g: (m.geom(g).name or f"g{g}") + "@" + m.body(m.geom_bodyid[g]).name
print("q deg", np.degrees(d.qpos[:6]).round(0), "| limits margin deg", np.degrees(np.minimum(d.qpos[:6] - m.jnt_range[:6, 0], m.jnt_range[:6, 1] - d.qpos[:6])).round(0))
print("ncon at reset", d.ncon, sorted({tuple(sorted((nm(c.geom1), nm(c.geom2)))) for c in d.contact[:d.ncon]})[:12])
a = np.zeros(6); a[0] = 1.0
for k in range(6):
    e.step(a)
    print(k, "lead", np.abs(e.q_cmd - d.qpos[:6]).round(4), "act force", d.actuator_force[:6].round(1), "ncon", d.ncon, "qvel", d.qvel[:6].round(2))
print("effort limits", robot.EFFORT, "kp", robot.KP)
