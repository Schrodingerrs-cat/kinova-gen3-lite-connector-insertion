# Final marker-size error per insertion attempt, from evaluated_runs_index.csv
import csv, re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = sorted(csv.DictReader(open("Insertion/evaluated_runs_index.csv")), key=lambda r: r["folder"])
style = {"aux": ("tab:blue", "o"), "usb": ("tab:green", "s"), "power": ("tab:red", "^")}
fig, ax = plt.subplots(figsize=(7, 3.6))
for i, r in enumerate(rows):
    c, m = style[r["wire"]]
    ds = re.search(r"\], (?:np\.float64\()?(-?[\d.]+)", r["message"])
    if ds:
        ax.plot(i + 1, float(ds.group(1)), m, color=c, ms=7)
    else:  # no size measurement: marker lost or stopped before servoing
        ax.plot(i + 1, -5.6, "x", color="k", ms=8, mew=2)
ax.axhspan(-2.5, 2.5, color="gray", alpha=0.2)
ax.set_ylim(-6.5, 3.5)
ax.set_yticks([-6, -4, -2, 0, 2])
ax.set_xlabel("Attempt (chronological order, 6 Dec 2026)", fontsize=11)
ax.set_ylabel("Marker side error (px)", fontsize=11)
ax.set_title("Final marker-size error, all 25 insertion attempts", fontsize=11)
from matplotlib.lines import Line2D
ax.legend(handles=[Line2D([], [], marker=m, color=c, ls="", label=w) for w, (c, m) in
                   {"aux": style["aux"], "USB-A": style["usb"], "power": style["power"]}.items()]
          + [Line2D([], [], marker="x", color="k", ls="", label="no size measurement")],
          loc="upper center", bbox_to_anchor=(0.5, -0.2), fontsize=9, ncol=4, frameon=False)
ax.text(0.5, 2.75, "reached criterion: |error| $\\leq$ 2.5 px", fontsize=9)
fig.tight_layout()
fig.savefig("figures/fig_insertion_depth_error.png", dpi=200)
