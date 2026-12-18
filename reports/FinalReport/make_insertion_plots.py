# Aggregate plots over the 25 evaluated insertion attempts, from each run's trajectory.csv
import csv, glob, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

col = {"aux": "tab:blue", "usb": "tab:green", "power": "tab:red"}
name = {"aux": "Audio", "usb": "USB-A", "power": "Power"}
runs = []
for d in sorted(glob.glob("Insertion/evaluated_runs/*/")):
    folder = os.path.basename(d.rstrip("/"))
    wire = folder.split("_")[1]
    ok = "REACHED" in folder
    t, side, togo, goal = [], [], [], []
    for r in csv.DictReader(open(d + "trajectory.csv")):
        t.append(float(r["t_s"])); side.append(float(r["side_px"]))
        togo.append(float(r["to_go_mm"])); goal.append(float(r["goal_side_px"]))
    runs.append((wire, ok, np.array(t), np.array(side), np.array(togo), np.array(goal)))

def per_cable(ykey, ylabel, title, fname, ylim=None):
    fig, axs = plt.subplots(1, 3, figsize=(10, 3.6), sharey=True)
    for ax, w in zip(axs, ["aux", "usb", "power"]):
        for wire, ok, t, side, togo, goal in runs:
            if wire != w: continue
            y = {"togo": togo, "err": side - goal}[ykey]
            ax.plot(t, y, color=col[w], lw=1.2, ls="-" if ok else "--", alpha=0.8)
        ax.set_title(name[w], fontsize=12)
        ax.set_xlabel("Time (s)", fontsize=11)
        ax.grid(alpha=0.3)
        if ylim: ax.set_ylim(*ylim)
    axs[0].set_ylabel(ylabel, fontsize=11)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout()
    fig.savefig(fname, dpi=200)

per_cable("togo", "Distance to goal (mm)",
          "Distance to the current goal, all attempts (dashed: not reached)",
          "images/fig_ins_distance_to_goal.png", (0, 260))

# run duration by cable
fig, ax = plt.subplots(figsize=(5, 3.6))
import json
for i, w in enumerate(["aux", "usb", "power"]):
    for d in sorted(glob.glob("Insertion/evaluated_runs/*_%s_*/" % w)):
        m = json.load(open(d + "metrics.json"))
        ok = "REACHED" in d
        ax.plot(i + np.random.RandomState(0).uniform(-.12, .12), m["duration_s"], "o" if ok else "x",
                color=col[w], ms=7, mew=2)
ax.set_xticks(range(3)); ax.set_xticklabels([name[w] for w in ["aux", "usb", "power"]], fontsize=11)
ax.set_ylabel("Run duration incl. release and retreat (s)", fontsize=10)
ax.set_title("Duration of each attempt (x: not reached)", fontsize=11)
ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("images/fig_ins_duration.png", dpi=200)
