"""Each action axis alone for 10 steps: realised tip displacement/rotation in the initial plug frame vs commanded. Usage: test_action_mapping.py seed"""
import sys, os, numpy as np
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import env
e = env.InsertEnv(seed=0)
for ax in range(6):
    e.reset(seed=int(sys.argv[1]))
    P0 = e.plug_T(); tip0 = (P0 @ [0, e.c["tip_len"], 0, 1])[:3]
    a = np.zeros(6); a[ax] = 1.0
    for _ in range(10): e.step(a)
    P1 = e.plug_T(); tip1 = (P1 @ [0, e.c["tip_len"], 0, 1])[:3]
    dp = P0[:3, :3].T @ (tip1 - tip0) * 1e3                                  # mm, in initial plug frame
    dw = np.degrees(Rot.from_matrix(P0[:3, :3].T @ P1[:3, :3]).as_rotvec())   # deg, in initial plug frame
    cmd = (env.VMAX * 0.5 * 1e3 if ax < 3 else np.degrees(env.WMAX * 0.5))
    print(f"axis {'vx vy vz wx wy wz'.split()[ax]}: commanded {cmd:5.1f} {'mm' if ax < 3 else 'deg'} | realised tip mm {dp.round(1)} rot deg {dw.round(1)}", flush=True)
