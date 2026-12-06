"""Held-out evaluation (seeds 100000+, full episodes from the fixed post-grasp pose). Usage: eval_rl.py MODE ACTOR_PT|none N OUT   (none = pure IBVS)"""
import sys, os, json, numpy as np, torch
from multiprocessing import Pool
import ibvs_rl as R
mode, pt, n, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]; workers = int(os.environ.get("WORKERS", "8")); RES = float(os.environ.get("VBRM_RES", "0.2"))
state = None
if pt != "none": state = {k: v.cpu() for k, v in torch.load(pt, map_location="cpu").items()}
seeds = list(range(100000, 100000 + n))
with Pool(workers) as pool:
    eps = [e for part in pool.map(R.worker, [(mode, RES, seeds[i::workers], state, False, None, None) for i in range(workers)]) for e in part]
rows = [e["row"] for e in eps]; os.makedirs(os.path.dirname(out) or ".", exist_ok=True); json.dump(rows, open(out, "w"))
def s(rr): return f"{sum(r['success'] for r in rr)}/{len(rr)}"
print("TOTAL", s(rows), "| by wire", {w: s([r for r in rows if r["wire"] == w]) for w in ("aux", "usb", "power")}, "| by clearance", {c: s([r for r in rows if r["clr"] == c]) for c in sorted({r["clr"] for r in rows})},
      "| unsafe", sum(r["bad"] for r in rows), "| engaged", sum(r["engaged"] for r in rows))
