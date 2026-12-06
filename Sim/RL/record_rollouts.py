"""Record full-state rollouts for local video rendering. Usage: record_rollouts.py POLICY OUTDIR CONN:SEED ...
POLICY = teacher | base | rlt:<actor.pt>   (base = results/dagger_est2 student; est2 inputs)"""
import sys, os, numpy as np, torch
os.environ.setdefault("VBRM_MODE", "est2")
import collections, env as E, dagger as DG, rlt as R

policy, out, pairs = sys.argv[1], sys.argv[2], sys.argv[3:]
os.makedirs(out, exist_ok=True)
base = DG.make_net(); BASE_DIR = policy[5:] if policy.startswith("base:") else "results/dagger_est2"
base.load_state_dict(torch.load(f"{BASE_DIR}/model.pt", map_location="cpu")); base.eval()
actor = None
if policy.startswith("rlt:"): actor = R.Actor(); actor.load_state_dict(torch.load(policy[4:], map_location="cpu"))
e = E.InsertEnv(seed=0)
for p in pairs:
    conn, seed = p.split(":"); seed = int(seed)
    o = e.reset(conn=conn, seed=seed, obs_dr=1.0); m, d = e.m, e.d; cam = m.camera("eih").id
    hist = collections.deque([np.zeros(DG.FD)] * DG.K, maxlen=DG.K); Q, I = [d.qpos.copy()], []; done = False
    while not done:
        if policy == "teacher": a = e.teacher()
        elif policy == "teacher_est": a = e.teacher_est(o)
        else:
            x = DG.vec(o, hist)
            with torch.no_grad():
                xt = torch.from_numpy(x); ar, tok = R.base_out(base, xt)
                a = (ar + (actor(xt, tok, ar) if actor is not None else 0)).clamp(-1, 1).numpy()
            if policy == "teacher": pass
        if policy == "teacher": DG.vec(o, hist)
        o, rew, done, info = e.step(a); Q.append(d.qpos.copy()); I.append([info["depth_mm"], info["lat_mm"], info["ang"]])
    np.savez_compressed(f"{out}/{conn}_{seed}.npz", qpos=np.array(Q), info=np.array(I), mocap_pos=d.mocap_pos[0], mocap_quat=d.mocap_quat[0], cam_pos=m.cam_pos[cam], cam_quat=m.cam_quat[cam],
                        conn=conn, seed=seed, clr=e.clr, policy=policy, success=bool(info["success"]), reward=float(rew), steps=e.t, contact_angle=-1.0 if info["contact_angle"] is None else info["contact_angle"])
    print(policy, conn, seed, "success", info["success"], "steps", e.t, flush=True)
