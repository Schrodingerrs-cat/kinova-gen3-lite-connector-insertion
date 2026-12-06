"""PPO for the two policies. Usage: train_rl.py MODE NAME ITERS EPS_PER_ITER WORKERS [BC_EPS]   MODE = residual | standalone
Training seeds 200000+, validation seeds 60000+ (deterministic policy); the held-out test seeds 100000+ are only used by eval_rl.py."""
import sys, os, json, time, copy, numpy as np, torch, torch.nn as nn
from multiprocessing import Pool
import ibvs_rl as R

mode, name, iters, eps, workers = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]); bc_eps = int(sys.argv[6]) if len(sys.argv) > 6 else 0
RES = float(os.environ.get("VBRM_RES", "0.2")); out = f"results/rl_{name}"; os.makedirs(out, exist_ok=True)
GAMMA, LAM = 0.995, 0.95
VF_WARMUP, BC_REG, BC_DECAY, LR_POL = int(os.environ.get("VF_WARMUP", "0")), float(os.environ.get("BC_REG", "0.0")), float(os.environ.get("BC_DECAY", "0.97")), float(os.environ.get("LR_POL", "0"))   # value warm-up iterations (policy frozen), pull toward the initial policy (decaying), policy lr override
CLR_CURR = [float(x) for x in os.environ.get("CLR_CURRICULUM", "").replace(":", ",").split(",") if x]      # clearance curriculum (m), generous first
KAPPA0, PROMOTE, STEP = float(os.environ.get("KAPPA0", "0.0")), float(os.environ.get("PROMOTE", "0.6")), float(os.environ.get("KSTEP", "0.25"))   # curriculum: difficulty kappa grows when validation success >= PROMOTE


def run(pool, seeds, state, explore, kappa, clr=None):
    ch = [seeds[i::workers] for i in range(workers)]
    return [e for part in pool.map(R.worker, [(mode, RES, c, state, explore, None, clr, kappa) for c in ch if len(c)]) for e in part]


def gae(ep, v):
    r, n = ep["R"], len(ep["R"]); adv = np.zeros(n, np.float32); last = 0.0
    for t in reversed(range(n)):
        nv = v[t + 1] if t + 1 < n else 0.0; delta = r[t] + GAMMA * nv - v[t]; last = delta + GAMMA * LAM * last; adv[t] = last
    return adv, adv + v


def main():
    torch.set_num_threads(4); hist = []
    with Pool(workers) as pool:
        probe = R.RLEnv(mode, RES); x0, _ = probe.reset(1); d = len(x0); net = R.AC(d, mode, len(probe.xp))
        if os.environ.get("INIT_PT"): net.load_state_dict(torch.load(os.environ["INIT_PT"], map_location="cpu")); print(json.dumps(dict(init_from=os.environ["INIT_PT"])), flush=True)   # reuse a saved clone
        elif mode == "standalone" and bc_eps:                        # behaviour cloning of IBVS demonstrations (noise injected for coverage, labels clean)
            t0 = time.time(); X, A = [], []
            for noise in (0.0, 0.1):
                ch = [list(range(300000 + int(noise * 1e4), 300000 + int(noise * 1e4) + bc_eps))[i::workers] for i in range(workers)]
                for part in pool.map(R.demo_worker, [(c, noise, [0.0, 0.25, 0.5, 0.75, 1.0]) for c in ch if len(c)]):
                    for x, a, ok in part: X.append(x); A.append(a)
            X, A = torch.from_numpy(np.concatenate(X)), torch.from_numpy(np.concatenate(A)); opt = torch.optim.Adam(net.pi.parameters(), 1e-3)
            for ep in range(40):
                perm = torch.randperm(len(X)); tot = 0.0
                for i in range(0, len(X), 512):
                    b = perm[i:i + 512]; loss = ((net.pi(X[b]) - A[b]) ** 2).mean(); opt.zero_grad(); loss.backward(); opt.step(); tot += float(loss) * len(b)
            print(json.dumps(dict(bc_samples=len(X), bc_loss=round(tot / len(X), 5), sec=round(time.time() - t0))), flush=True)
        torch.save(net.state_dict(), f"{out}/init.pt"); ref = copy.deepcopy(net.pi).requires_grad_(False); lam = BC_REG
        opt = torch.optim.Adam([{"params": net.pi.parameters(), "lr": LR_POL or (3e-4 if mode == "residual" else 1e-4)}, {"params": net.v.parameters(), "lr": 3e-4}, {"params": [net.logstd], "lr": LR_POL or 1e-4}]); best = -1; kappa = KAPPA0; ci = 0; clr = CLR_CURR[0] if CLR_CURR else None
        for it in range(iters + 1):
            t0 = time.time(); st = {k: v.cpu() for k, v in net.state_dict().items()}
            val = run(pool, list(range(60000, 60032)), st, False, kappa, clr); vs = sum(e["row"]["success"] for e in val)
            final_stage = (kappa >= 1.0) and (not CLR_CURR or ci == len(CLR_CURR) - 1)
            if final_stage and vs >= best: best = vs; torch.save(net.state_dict(), f"{out}/best.pt")
            if not final_stage: torch.save(net.state_dict(), f"{out}/best.pt")
            eps_ = run(pool, list(range(200000 + it * 1000, 200000 + it * 1000 + eps)), st, True, kappa, clr) if it < iters else []
            ts = sum(e["row"]["success"] for e in eps_)
            if eps_:
                Xs, XPs, Zs, LPs, ADV, RET = [], [], [], [], [], []
                allX = torch.from_numpy(np.concatenate([e["XP"] for e in eps_]))
                with torch.no_grad(): V = net.v(allX).squeeze(-1).numpy()
                o = 0
                for e in eps_:
                    n = len(e["R"]); a, rt = gae(e, V[o:o + n]); o += n; Xs.append(e["X"]); XPs.append(e["XP"]); Zs.append(e["Z"]); LPs.append(e["LP"]); ADV.append(a); RET.append(rt)
                X, XP, Z, LP, ADV, RET = [torch.from_numpy(np.concatenate(v)) for v in (Xs, XPs, Zs, LPs, ADV, RET)]; ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)
                for epoch in range(8):
                    perm = torch.randperm(len(X))
                    for i in range(0, len(X), 1024):
                        b = perm[i:i + 1024]; dist = net.dist(X[b]); lp = dist.log_prob(Z[b]).sum(-1); ratio = (lp - LP[b]).exp()
                        pl = -torch.min(ratio * ADV[b], ratio.clamp(0.8, 1.2) * ADV[b]).mean(); vl = ((net.v(XP[b]).squeeze(-1) - RET[b]) ** 2).mean()
                        reg = lam * ((net.pi(X[b]) - ref(X[b])) ** 2).mean()
                        loss = (0.0 * pl if it < VF_WARMUP else pl) + 0.5 * vl + (0.0 if it < VF_WARMUP else reg); opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(net.parameters(), 0.5); opt.step()
            hist.append(dict(iter=it, kappa=kappa, clr=clr, val_success=vs, val_n=len(val), train_success=ts, train_n=len(eps_), logstd=[round(float(v), 2) for v in net.logstd], sec=round(time.time() - t0)))
            print(json.dumps(hist[-1]), flush=True)
            lam *= BC_DECAY
            if vs >= PROMOTE * len(val):
                if CLR_CURR and ci < len(CLR_CURR) - 1: ci += 1; clr = CLR_CURR[ci]
                elif kappa < 1.0: kappa = min(1.0, kappa + STEP)
        torch.save(net.state_dict(), f"{out}/last.pt")
    json.dump(dict(mode=mode, res=RES, history=hist, best_val=best), open(f"{out}/summary.json", "w"), indent=1)


if __name__ == "__main__":
    main()
