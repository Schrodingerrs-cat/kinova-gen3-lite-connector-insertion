"""Held-out evaluation of base-only and base+residual at the clearance set by VBRM_CLEARANCE. Usage: eval_policy.py OUT ACTOR_PT N WORKERS"""
import sys, os, json, torch
os.environ.setdefault("VBRM_MODE", "est2")
import dagger as DG, rlt as R
out, actor_pt, n, workers = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
os.environ["VBRM_BASE"] = "results/dagger_est2/model.pt"; os.makedirs(out, exist_ok=True)
a = R.Actor(); a.load_state_dict(torch.load(actor_pt, map_location="cpu")); st = {k: v.cpu() for k, v in a.state_dict().items()}
from multiprocessing import Pool
res = {}
with Pool(workers) as pool:
    for tag, ua in (("base_only", False), ("base_plus_residual", True)):
        _, rows = R.collect(pool, list(range(100000, 100000 + n)), st, False, 1.0, workers, use_actor=ua)
        res[tag] = DG.summary(rows); json.dump(rows, open(f"{out}/{tag}.json", "w")); print(tag, json.dumps(res[tag]), flush=True)
json.dump(dict(clearance_m=float(os.environ.get("VBRM_CLEARANCE", "0.0005")), results=res), open(f"{out}/summary.json", "w"), indent=1)
