"""DAgger: student sees only deployable observations (marker features, joints, history) and imitates the privileged teacher.
Usage: dagger.py NAME OBS_DR_TRAIN ITERS EPS_PER_ITER WORKERS     (runs on turing, CPU workers)"""
import sys, os, json, time, collections, numpy as np, torch, torch.nn as nn
from multiprocessing import Pool
import env as E

MODE = os.environ.get("VBRM_MODE", "feat")                      # feat = deployable marker features; priv = true tip pose (diagnostic only)
K = 4
FD = {"feat": 11, "feat2": 13, "feat3": 16, "priv": 6, "est": 7, "est2": 7}[MODE]
HK = K if MODE.startswith("feat") else 1                         # frame history only for raw-feature modes
D_OBS = FD * HK + 6 + 6 + 6 + 3        # features (or privileged pose) + q + dq + previous action + connector one-hot
_env = None


def make_net():
    return nn.Sequential(nn.Linear(D_OBS, 256), nn.ReLU(), nn.Linear(256, 256), nn.ReLU(), nn.Linear(256, 6), nn.Tanh())


def vec(o, hist):
    cur = o["priv"] if MODE == "priv" else (np.r_[o["est"], float(o["valid"])] if MODE == "est" else (np.r_[o["est2"], float(o["valid"])] if MODE == "est2" else (np.r_[o["feat"], o["depth"]] if MODE == "feat2" else (np.r_[o["feat"], o["depth"], o["orient"]] if MODE == "feat3" else o["feat"]))))
    hist.append(cur); h = list(hist)[-HK:]
    oh = np.eye(3)[o["conn"]]
    return np.concatenate(h + [o["q"], o["dq"], o["prev_a"], oh]).astype(np.float32)


def rollout(args):
    global _env
    seeds, state, beta, scale = args[:4]; clr = args[4] if len(args) > 4 else None
    torch.set_num_threads(1)
    if _env is None:
        if os.environ.get("VBRM_CLEAN") == "1": E.PX_NOISE = E.TIP_NOISE = 0.0
        _env = E.InsertEnv(seed=0)
    net = make_net();
    if state is not None: net.load_state_dict(state)
    X, Y, rows = [], [], []
    for s in seeds:
        rng = np.random.default_rng(s + 777)
        o = _env.reset(seed=s, obs_dr=scale, clearance=clr); hist = collections.deque([np.zeros(FD)] * K, maxlen=K); done = False; rew = 0.0
        while not done:
            x = vec(o, hist); at = _env.teacher_est(o) if os.environ.get("VBRM_TEACHER") == "est" else _env.teacher()
            X.append(x); Y.append(at.astype(np.float32))
            a = at if (state is None or rng.random() < beta) else net(torch.from_numpy(x)).detach().numpy()
            o, rew, done, info = _env.step(a)
        rows.append(dict(seed=s, conn=_env.conn, clr=_env.clr, success=bool(info["success"]), reward=float(rew), steps=_env.t, contact_angle=info["contact_angle"], bad=bool(info["bad"]), lat_mm=float(info["lat_mm"]), depth_mm=float(info["depth_mm"]), ang=float(info["ang"])))
    return np.array(X), np.array(Y), rows


def run(pool, seeds, state, beta, scale, workers, clr=None):
    chunks = [seeds[i::workers] for i in range(workers)]
    out = pool.map(rollout, [(c, state, beta, scale, clr) for c in chunks if len(c)])
    return np.concatenate([o[0] for o in out]), np.concatenate([o[1] for o in out]), [r for o in out for r in o[2]]


def summary(rows):
    n = len(rows); s = sum(r["success"] for r in rows)
    ca = [r["contact_angle"] for r in rows if r["contact_angle"] is not None]
    return dict(n=n, success=s, rate=round(s / max(n, 1), 3), by_conn={c: f'{sum(r["success"] for r in rows if r["conn"] == c)}/{sum(r["conn"] == c for r in rows)}' for c in E.CONNS},
                reward_mean=round(float(np.mean([r["reward"] for r in rows])), 3), contact_angle_median=round(float(np.median(ca)), 2) if ca else None,
                unsafe=sum(r["bad"] for r in rows), steps_median_success=int(np.median([r["steps"] for r in rows if r["success"]] or [0])))


def main():
    name, dr_train, iters, eps, workers = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5])
    out = f"results/dagger_{name}"; os.makedirs(out, exist_ok=True)
    net = make_net(); opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-5); torch.set_num_threads(4)
    X = np.zeros((0, D_OBS), np.float32); Y = np.zeros((0, 6), np.float32); hist = []
    with Pool(workers) as pool:
        for it in range(iters + 1):
            t0 = time.time(); seeds = list(range(1000 * (it + 1), 1000 * (it + 1) + eps))
            beta = 1.0 if it == 0 else 0.5 ** it
            x, y, rows = run(pool, seeds, None if it == 0 else {k: v.cpu() for k, v in net.state_dict().items()}, beta, dr_train, workers)
            X, Y = np.concatenate([X, x]), np.concatenate([Y, y])
            Xt, Yt = torch.from_numpy(X), torch.from_numpy(Y); n = len(Xt)
            for ep in range(25 if it == 0 else 12):
                perm = torch.randperm(n)
                for i in range(0, n, 512):
                    b = perm[i:i + 512]; loss = ((net(Xt[b]) - Yt[b]) ** 2).mean(); opt.zero_grad(); loss.backward(); opt.step()
            hist.append(dict(iter=it, beta=beta, data=n, rollout=summary(rows), loss=float(loss), sec=round(time.time() - t0)))
            print(json.dumps(hist[-1]), flush=True)
        torch.save(net.state_dict(), f"{out}/model.pt")
        st = {k: v.cpu() for k, v in net.state_dict().items()}; final = {}
        for clr in [float(x) for x in os.environ.get("VBRM_CLEARANCES", "0.0005").replace(":", ",").split(",")]:   # held-out test at each clearance, nominal observation randomisation
            _, _, rows = run(pool, list(range(100000, 100096)), st, 0.0, 1.0, workers, clr)
            final[f"test_clearance_{clr}"] = summary(rows); json.dump(rows, open(f"{out}/eval_clr{clr}.json", "w"))
            print("FINAL clearance", clr, json.dumps(final[f"test_clearance_{clr}"]), flush=True)
    json.dump(dict(name=name, dr_train=dr_train, history=hist, final=final), open(f"{out}/summary.json", "w"), indent=1)


if __name__ == "__main__":
    main()
