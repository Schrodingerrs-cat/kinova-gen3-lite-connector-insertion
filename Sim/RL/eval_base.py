"""Held-out evaluation of a DAgger student under a condition set by env vars (VBRM_BOARD, VBRM_NOISE_SCALE, obs scale arg). Usage: eval_base.py OUT BASE_DIR EPS_PER_CLEARANCE OBS_SCALE WORKERS"""
import sys, os, json
os.environ.setdefault("VBRM_MODE", "est2")
import dagger as DG, env as E
from multiprocessing import Pool
out, base_dir, n, scale, workers = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5])
os.makedirs(out, exist_ok=True)
import torch
st = {k: v for k, v in torch.load(f"{base_dir}/model.pt", map_location="cpu").items()}
res, allrows = {}, []
with Pool(workers) as pool:
    for clr in [float(x) for x in os.environ.get("VBRM_CLEARANCES", "0.0005").replace(":", ",").split(",")]:
        _, _, rows = DG.run(pool, list(range(100000, 100000 + n)), st, 0.0, scale, workers, clr)
        res[f"clr_{clr}"] = DG.summary(rows); allrows += rows; print(clr, json.dumps(res[f"clr_{clr}"]), flush=True)
json.dump(allrows, open(f"{out}/rows.json", "w")); json.dump(res, open(f"{out}/summary.json", "w"), indent=1)
tot = DG.summary(allrows); print("ALL", json.dumps(tot), flush=True)
