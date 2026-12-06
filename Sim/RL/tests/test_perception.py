"""Perception stage accuracy: estimated tip pose in socket frame vs truth, bucketed by distance to the wall. Usage: test_perception.py n_eps seed0 obs_dr"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import env
n, s0, scale = int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3])
e = env.InsertEnv(seed=0); buckets = {"100-250": [], "50-100": [], "20-50": [], "5-20": [], "0-5": []}
for i in range(n):
    o = e.reset(seed=s0 + i, obs_dr=scale); done = False
    while not done:
        tip, ang, roll = e.tip_in_socket(); dist = -tip[1] * 1e3
        KEY = os.environ.get("VBRM_EST", "est")
        if o["valid"] and np.any(o[KEY]):
            err = (o[KEY][:3] - o["priv"][:3]) * 0.1 * 1e3                      # mm in socket frame (x lateral, y axial, z lateral)
            rv = np.degrees(np.linalg.norm(o[KEY][3:] - o["priv"][3:]))
            key = "100-250" if dist > 100 else "50-100" if dist > 50 else "20-50" if dist > 20 else "5-20" if dist > 5 else "0-5"
            buckets[key].append([abs(err[0]), abs(err[1]), abs(err[2]), rv])
        o, r, done, info = e.step(e.teacher())
print("obs_dr scale", scale, "; abs error medians / p90 by distance to wall (mm): lateral x, axial y, lateral z, rotation deg")
for k, v in buckets.items():
    if v:
        a = np.array(v); print(f"  {k:8s} n={len(a):5d} median {np.median(a, 0).round(2)} p90 {np.percentile(a, 90, axis=0).round(2)}", flush=True)
