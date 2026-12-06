"""Rotation-only commands: does the tip stay put? Compares kinematic tip (hand-fixed site), welded plug tip, and joint tracking. Usage: test_rotation_leak.py seed"""
import sys, os, numpy as np
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import env
e = env.InsertEnv(seed=0)
for ax in (3, 4, 5):
    e.reset(seed=int(sys.argv[1])); m, d = e.m, e.d; sid = m.site("tip").id
    site0 = d.site_xpos[sid].copy(); plug0 = (e.plug_T() @ [0, e.c["tip_len"], 0, 1])[:3]; q0 = d.qpos[:6].copy()
    a = np.zeros(6); a[ax] = 1.0; cmd_dq = np.zeros(6)
    for _ in range(10):
        q_before = d.qpos[:6].copy(); e.step(a); cmd_dq += e.q_cmd - q_before
    mujoco_site = d.site_xpos[sid]; plug1 = (e.plug_T() @ [0, e.c["tip_len"], 0, 1])[:3]
    print(f"axis {'wx wy wz'.split()[ax-3]}: kinematic tip moved {np.linalg.norm(mujoco_site-site0)*1e3:5.1f} mm | plug tip moved {np.linalg.norm(plug1-plug0)*1e3:5.1f} mm | "
          f"realised dq/commanded dq per joint {((d.qpos[:6]-q0)/np.where(abs(cmd_dq)<1e-9,1,cmd_dq)).round(2)} | plug-vs-hand weld gap {np.linalg.norm(plug1-mujoco_site)*1e3:.1f} mm", flush=True)
