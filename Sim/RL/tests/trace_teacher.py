"""Trace one teacher episode: where the tip goes and what is commanded. Usage: trace_teacher.py seed"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import env, mujoco
conn = sys.argv[2] if len(sys.argv) > 2 else None
e = env.InsertEnv(seed=0); e.reset(conn=conn, seed=int(sys.argv[1])); print("conn", e.conn, "dr", {k: round(v, 3) for k, v in e.dr.items()})
for k in range(200):
    a = e.teacher(); o, r, done, info = e.step(a)
    if k % 8 == 0 or done:
        tip, ang, roll = e.tip_in_socket()
        print(k, "tip_mm", (tip * 1e3).round(1), "ang", round(ang, 1), "a", a.round(2), "lead", np.abs(e.q_cmd - e.d.qpos[:6]).max().round(3), "push", e.push, "weldgap_mm", round(1e3 * np.linalg.norm(e.plug_T()[:3, 3] - (e.d.xpos[e.m.body("end_effector_link").id] + e.d.xmat[e.m.body("end_effector_link").id].reshape(3, 3) @ e.T_ee_plug[:3, 3])), 1), "robot_contact", e.robot_contacts(), "act_force_max", np.abs(e.d.actuator_force[:6]).max().round(1), flush=True)
    if done: break
