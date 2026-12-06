"""RLT-style residual TD3 on a frozen DAgger student. Reward: sparse terminal (success minus steep-angle deduction, from env). Runs on turing.
Usage: VBRM_MODE=est2 rlt.py NAME BASE_DIR ROUNDS EPS_PER_ROUND WORKERS
Design (plan B2): base frozen; its last hidden layer is the 'RL token'; actor sees [obs, token, base action (50% dropout)]; action = base + RES*tanh(actor);
TD3 critics, BC-style pull of the action toward the base action; base-only data first so sparse reward is seen from the start."""
import sys, os, json, time, collections, numpy as np, torch, torch.nn as nn
from multiprocessing import Pool
os.environ.setdefault("VBRM_MODE", "est2")
import dagger as DG
import env as E

RES, ALPHA, GAMMA, NOISE = float(os.environ.get("VBRM_RES", "0.25")), 2.5, 0.99, 0.05      # ALPHA: TD3+BC normalisation of the value term (smoke test: unnormalised Q pulled the actor off the base)
_env, _base = None, None


def mlp(i, o, h=256): return nn.Sequential(nn.Linear(i, h), nn.ReLU(), nn.Linear(h, h), nn.ReLU(), nn.Linear(h, o))


class Actor(nn.Module):
    def __init__(self):
        super().__init__(); self.f = mlp(DG.D_OBS + 256 + 6, 6)
        nn.init.zeros_(self.f[-1].weight); nn.init.zeros_(self.f[-1].bias)      # starts as the base policy
    def forward(self, x, tok, aref): return RES * torch.tanh(self.f(torch.cat([x, tok, aref], -1)))


def base_out(base, x):
    h = base[:4](x); return base[5](base[4](h)), h                              # base action, token (last hidden layer)


def rollout(args):
    global _env, _base
    seeds, astate, explore, scale, use_actor = args
    torch.set_num_threads(1)
    if _env is None: _env = E.InsertEnv(seed=0)
    if _base is None:
        _base = DG.make_net(); _base.load_state_dict(torch.load(os.environ["VBRM_BASE"], map_location="cpu")); _base.eval()
    actor = Actor()
    if astate is not None: actor.load_state_dict(astate)
    T, rows = [], []
    for s in seeds:
        rng = np.random.default_rng(s + 99)
        o = _env.reset(seed=s, obs_dr=scale); hist = collections.deque([np.zeros(DG.FD)] * DG.K, maxlen=DG.K); done = False; x = DG.vec(o, hist)
        while not done:
            with torch.no_grad():
                xt = torch.from_numpy(x); ar, tok = base_out(_base, xt)
                d = actor(xt, tok, ar) if use_actor else torch.zeros(6)
            a = np.clip(ar.numpy() + d.numpy() + (rng.normal(0, NOISE, 6) if explore else 0), -1, 1)
            o, rew, done, info = _env.step(a); x2 = DG.vec(o, hist)
            T.append((x, a.astype(np.float32), float(rew), x2, float(done and not info["timeout"]))); x = x2
        rows.append(dict(seed=s, conn=_env.conn, success=bool(info["success"]), reward=float(rew), steps=_env.t, contact_angle=info["contact_angle"], bad=bool(info["bad"]),
                         lat_mm=float(info["lat_mm"]), depth_mm=float(info["depth_mm"]), ang=float(info["ang"])))
    return T, rows


def collect(pool, seeds, astate, explore, scale, workers, use_actor=True):
    out = pool.map(rollout, [(seeds[i::workers], astate, explore, scale, use_actor) for i in range(workers) if len(seeds[i::workers])])
    return [t for o in out for t in o[0]], [r for o in out for r in o[1]]


def main():
    name, base_dir, rounds, eps, workers = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5])
    os.environ["VBRM_BASE"] = os.path.join(base_dir, "model.pt"); out = f"results/rlt_{name}"; os.makedirs(out, exist_ok=True)
    base = DG.make_net(); base.load_state_dict(torch.load(os.environ["VBRM_BASE"], map_location="cpu")); base.eval()
    for p in base.parameters(): p.requires_grad_(False)
    actor, actor_t = Actor(), Actor(); actor_t.load_state_dict(actor.state_dict())
    q1, q2, q1t, q2t = [mlp(DG.D_OBS + 6, 1) for _ in range(4)]; q1t.load_state_dict(q1.state_dict()); q2t.load_state_dict(q2.state_dict())
    oa = torch.optim.Adam(actor.parameters(), 3e-4); oq = torch.optim.Adam(list(q1.parameters()) + list(q2.parameters()), 3e-4)
    buf = [np.zeros((0, DG.D_OBS), np.float32), np.zeros((0, 6), np.float32), np.zeros(0, np.float32), np.zeros((0, DG.D_OBS), np.float32), np.zeros(0, np.float32)]
    hist, step = [], 0; torch.set_num_threads(4)
    with Pool(workers) as pool:
        for r in range(rounds + 1):
            t0 = time.time(); st = {k: v.cpu() for k, v in actor.state_dict().items()}
            tr, rows = collect(pool, list(range(200000 + r * 1000, 200000 + r * 1000 + eps)), st, True, 1.0, workers, use_actor=(r > 0))   # round 0: base only + noise
            for i, col in enumerate(zip(*tr)): buf[i] = np.concatenate([buf[i], np.array(col, np.float32)])
            X, A, R, X2, Dn = [torch.from_numpy(b) for b in buf]; n = len(X)
            for u in range(3000 if r > 0 else 1000):
                idx = torch.randint(0, n, (256,)); x, a, rew, x2, dn = X[idx], A[idx], R[idx], X2[idx], Dn[idx]
                with torch.no_grad():
                    ar2, tok2 = base_out(base, x2)
                    a2 = (ar2 + actor_t(x2, tok2, ar2) + (torch.randn(256, 6) * 0.1).clamp(-0.2, 0.2)).clamp(-1, 1)
                    y = rew + GAMMA * (1 - dn) * torch.min(q1t(torch.cat([x2, a2], -1)), q2t(torch.cat([x2, a2], -1))).squeeze(-1)
                lq = ((q1(torch.cat([x, a], -1)).squeeze(-1) - y) ** 2).mean() + ((q2(torch.cat([x, a], -1)).squeeze(-1) - y) ** 2).mean()
                oq.zero_grad(); lq.backward(); oq.step()
                if u % 2 == 1 and r > 0:
                    with torch.no_grad(): ar, tok = base_out(base, x)
                    ar_in = ar * (torch.rand(256, 1) > 0.5)                                   # reference-action dropout
                    ap = (ar + actor(x, tok, ar_in)).clamp(-1, 1)
                    qv = q1(torch.cat([x, ap], -1)); la = -(ALPHA / qv.abs().mean().detach()) * qv.mean() + ((ap - ar) ** 2).mean()
                    oa.zero_grad(); la.backward(); oa.step()
                    for net, tgt in ((actor, actor_t), (q1, q1t), (q2, q2t)):
                        for p, pt in zip(net.parameters(), tgt.parameters()): pt.data.mul_(0.995).add_(0.005 * p.data)
            st = {k: v.cpu() for k, v in actor.state_dict().items()}
            _, ev = collect(pool, list(range(150000, 150032)), st, False, 1.0, workers, use_actor=True)
            hist.append(dict(round=r, buffer=n, train_success=sum(x_["success"] for x_ in rows), train_n=len(rows), eval=DG.summary(ev), sec=round(time.time() - t0)))
            print(json.dumps(hist[-1]), flush=True)
        torch.save(actor.state_dict(), f"{out}/actor.pt"); st = {k: v.cpu() for k, v in actor.state_dict().items()}; final = {}
        for scale in (0.0, 1.0, 2.0):
            for tag, ua in (("base_only", False), ("base_plus_residual", True)):
                _, rows = collect(pool, list(range(100000, 100000 + int(os.environ.get("VBRM_FINALN", 96)))), st, False, scale, workers, use_actor=ua)
                final[f"{tag}_obs_dr_{scale}"] = DG.summary(rows); json.dump(rows, open(f"{out}/eval_{tag}_{scale}.json", "w"))
                print("FINAL", tag, scale, json.dumps(final[f"{tag}_obs_dr_{scale}"]), flush=True)
    json.dump(dict(name=name, base=base_dir, res=RES, alpha=ALPHA, gamma=GAMMA, history=hist, final=final), open(f"{out}/summary.json", "w"), indent=1)


if __name__ == "__main__":
    main()
