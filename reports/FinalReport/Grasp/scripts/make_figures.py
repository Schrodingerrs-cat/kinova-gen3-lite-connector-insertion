"""Derived figures of the grasping methodology section. Run from the repository: python3 reports/FinalReport/Grasp/scripts/make_figures.py [colour|accuracy|sequence|flow]
Reads the saved runs under Media/ and the head-mode configuration under Code/Grasp/config/. Writes to reports/FinalReport/Grasp/figures/ and Grasp/data/."""
import csv, json, pathlib, sys
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch

ROOT = pathlib.Path(__file__).resolve().parents[4]
OUT, DATA = ROOT / "reports/FinalReport/Grasp/figures", ROOT / "reports/FinalReport/Grasp/data"
sys.path.insert(0, str(ROOT / "Code/Grasp"))
from housing_grasp import cables  # noqa: E402
from housing_grasp.color_marker import marker_mask, marker_points, sticker_rect  # noqa: E402
from housing_grasp.config import load_config  # noqa: E402

plt.rcParams.update({"font.size": 10, "axes.titlesize": 11, "axes.labelsize": 10, "figure.dpi": 150, "font.family": "DejaVu Sans"})
COL = dict(usb_a="#1fa23a", aux="#e0489a", power="#1f6fe0")
NAME = dict(usb_a="USB-A", aux="Audio (aux)", power="Power")


def colour():
    """Fig: the three cables found by colour in one frame, and the hue overlap of the green and the blue connector."""
    search = cables.load()[0]["search"]
    img = cv2.imread(str(ROOT / "Media/Grasp/work/colour_frames/home_20261206_162246.png"))
    x0, x1, y0, y1 = 235, 475, 195, 325
    crop = cv2.cvtColor(img[y0:y1, x0:x1].copy(), cv2.COLOR_BGR2RGB)
    big = cv2.resize(crop, None, fx=4, fy=4, interpolation=cv2.INTER_CUBIC)
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 3.6), gridspec_kw=dict(width_ratios=[1.35, 1]))
    a.imshow(big)
    for n in cables.names():
        m = marker_mask(img, {**search, **cables.load(n)[1]["marker"]})[y0:y1, x0:x1].astype(np.uint8)
        m = cv2.resize(m, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
        cs = [c for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0] if cv2.contourArea(c) > 200]
        for i, c in enumerate(cs):
            a.plot(*np.vstack([c[:, 0], c[:1, 0]]).T, "-", c=COL[n], lw=2, label=NAME[n] if i == 0 else None)
    a.legend(loc="lower right", fontsize=9, framealpha=0.9, title="colour mask outline")
    a.set_title("(a) Cables of one frame found by colour (home view)")
    a.axis("off")
    # (b) hue of the green sticker and the blue plug, four saved scan views, regions found by the masks and kept apart
    g, bl = {**search, **cables.load("usb_a")[1]["marker"]}, {**search, **cables.load("power")[1]["marker"]}
    gh, bh = [], []
    for scan in ("20261201_203228", "20261201_144346", "20261201_160326", "20261201_132917"):
        f = ROOT / "Media/Grasp/work/scans" / scan / "view_02.npz"
        if not f.exists():
            continue
        im = dict(np.load(f))["color"]; hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
        gm, bm = marker_mask(im, g), marker_mask(im, bl)
        k = np.ones((31, 31), np.uint8); ng, nb = cv2.dilate(gm.astype(np.uint8), k).astype(bool), cv2.dilate(bm.astype(np.uint8), k).astype(bool)
        ok = (hsv[..., 1] >= 100) & (hsv[..., 2] >= 40) & (hsv[..., 0] >= 70) & (hsv[..., 0] <= 112)
        gh.append(hsv[..., 0][ng & ~nb & ok]); bh.append(hsv[..., 0][nb & ~ng & ok])
    gh, bh = np.concatenate(gh), np.concatenate(bh); bins = np.arange(70, 113)
    b.hist(gh, bins, weights=np.full(len(gh), 100 / len(gh)), color=COL["usb_a"], alpha=0.75, label="green sticker (%d px)" % len(gh))
    b.hist(bh, bins, weights=np.full(len(bh), 100 / len(bh)), color=COL["power"], alpha=0.75, label="blue plug (%d px)" % len(bh))
    b.axvspan(97, 100, color="0.6", alpha=0.35, label="rejected band (blob median 97-100)")
    b.set_xlabel("OpenCV hue (0-179)"); b.set_ylabel("share of the connector's pixels (%)"); b.legend(fontsize=8)
    b.set_title("(b) Hue of the two neighbouring colours")
    fig.tight_layout(); fig.savefig(OUT / "fig_colour_segmentation.png", dpi=200); plt.close(fig)


def accuracy():
    """Fig: the planned grasp centre against the multi-view scan estimate: first close view that sees the cable vs the mean over the views that see it."""
    full = load_config(ROOT / "Code/Grasp/config/grasp.yaml", allow_unscanned=True); search = cables.load()[0]["search"]; rows = []
    for cab in ("usb_a", "aux", "power"):
        g = {**full["color_marker"], **search, **cables.load(cab)[1]["marker"], **cables.load(cab)[1].get("head", {})}
        for R in sorted((ROOT / "Media/Task").glob("run_20261206_*")):
            for p in sorted(R.glob(cab + "/pick_*")):
                cv_ = sorted((p / "color_views").glob("2026*")); pl = sorted((p / "plan").glob("2026*/plan.json"))
                if not (cv_ and pl):
                    continue
                if json.load(open(pl[-1]))["sticker_rect"]["long_m"] * 1000 < {"usb_a": 8, "aux": 10, "power": 20}[cab]:
                    continue                                     # the plan came from a fragment of the connector's colour region (reported separately)
                tgt = np.array(json.load(open(cv_[-1] / "target.json"))["sticker_m"]); cs = {}
                for k, f in enumerate(sorted(cv_[-1].glob("view_0*.npz"))):
                    v = dict(np.load(f))
                    try:
                        gp = marker_points(v["depth"], v["color"], v["K"], v["T_BC"], g, tgt); gp = gp[np.linalg.norm(gp[:, :2] - tgt[:2], axis=1) < search["near_target_m"]]
                        if len(gp) >= search["min_marker_points"]:
                            cs[k] = sticker_rect(v["color"], v["K"], v["T_BC"], np.median(gp, 0), g)["center_xy"] * 1000
                    except Exception:
                        pass
                if 1 in cs and 2 in cs:
                    scan = tgt[:2] * 1000; first = min(cs)
                    rows.append((cab, R.name[-6:], p.name, np.linalg.norm(cs[first] - scan), np.linalg.norm(np.mean(list(cs.values()), 0) - scan), len(cs), first, np.linalg.norm(cs[1] - cs[2])))
    with open(DATA / "planning_error_per_pick.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["cable", "run_time", "pick", "first_view_error_mm", "mean_of_views_error_mm", "views_seeing_cable", "first_view_index", "left_right_view_distance_mm"]); w.writerows([(*r[:3], *("%.2f" % x for x in r[3:5]), r[5], r[6], "%.2f" % r[7]) for r in rows])
    fig, ax = plt.subplots(figsize=(7, 4)); rng = np.random.default_rng(0)
    for i, cab in enumerate(("usb_a", "aux", "power")):
        r = np.array([(x[3], x[4]) for x in rows if x[0] == cab])
        for j, (lab, c) in enumerate((("first view", "0.55"), ("mean of the views", COL[cab]))):
            pos = i * 3 + j
            bp = ax.boxplot(r[:, j], positions=[pos], widths=0.7, patch_artist=True, showfliers=False, medianprops=dict(color="k"))
            bp["boxes"][0].set(facecolor=c, alpha=0.55)
            ax.scatter(pos + rng.uniform(-0.18, 0.18, len(r)), r[:, j], s=12, c="k", alpha=0.6, zorder=3)
            ax.text(pos, 14.6, "%.1f" % np.mean(r[:, j]), ha="center", fontsize=9)
        ax.text(i * 3 + 0.5, -2.7, "%s\nn = %d picks" % (NAME[cab], len(r)), ha="center", va="top", fontsize=9)
    ax.set_xticks([0, 1, 3, 4, 6, 7]); ax.set_xticklabels(["first\nview", "mean of\nviews"] * 3, fontsize=8)
    ax.set_ylim(0, 15.6); ax.set_ylabel("distance to the multi-view scan estimate (mm)"); ax.set_xlim(-0.8, 7.8)
    ax.set_title("Planned grasp centre: one close view versus the mean of the views\n(numbers above the boxes: mean in mm; dots: individual picks)", fontsize=10)
    ax.grid(axis="y", alpha=0.3); fig.tight_layout(); fig.subplots_adjust(bottom=0.25); fig.savefig(OUT / "fig_planning_accuracy.png", dpi=200); plt.close(fig)
    print("accuracy rows:", len(rows))


def sequence():
    """Fig: execution of one pick per cable from the wrist camera video: close view, descent, closed gripper, after the lift."""
    runs = [("power", "run_20261206_193451"), ("aux", "run_20261206_193451"), ("usb_a", "run_20261206_193451")]
    fig, axes = plt.subplots(3, 4, figsize=(11, 6.2))
    for r, (cab, run) in enumerate(runs):
        p = ROOT / "Media/Task" / run / cab / "pick_1"
        tr = list(csv.DictReader(open(p / "trajectory.csv"))); t = np.array([float(x["t_s"]) for x in tr]); g = np.array([float(x["gripper_rad"]) for x in tr]); tc = t[int(np.argmax(g > 0.3))]
        cap = cv2.VideoCapture(str(p / "videos/camera.mp4")); fps = cap.get(cv2.CAP_PROP_FPS) or 10; n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)); dur = n / fps
        lag = t[-1] - dur                                          # the trajectory log starts a few seconds before the video; both end together
        print(cab, "trajectory %.1f s, video %.1f s, closing at log time %.1f s (video time %.1f s)" % (t[-1], dur, tc, tc - lag))
        for c, (dt, lab) in enumerate(((-9.0, "approach to the pre-grasp pose"), (-2.5, "descent"), (0.6, "gripper closed"), (None, "after the lift"))):
            idx = n - 1 if dt is None else int(np.clip((tc - lag + dt) * fps, 0, n - 1)); cap.set(cv2.CAP_PROP_POS_FRAMES, idx); ok, f = cap.read()
            ax = axes[r, c]; ax.imshow(cv2.cvtColor(f, cv2.COLOR_BGR2RGB) if ok else np.zeros((10, 10, 3))); ax.axis("off")
            if r == 0: ax.set_title(lab, fontsize=10)
            if c == 0: ax.text(-0.02, 0.5, NAME[cab], transform=ax.transAxes, rotation=90, ha="right", va="center", fontsize=10)
    fig.tight_layout(); fig.savefig(OUT / "fig_execution_sequences.png", dpi=170); plt.close(fig)


def flow():
    """Fig: the grasping pipeline."""
    fig, ax = plt.subplots(figsize=(11, 4.3)); ax.axis("off"); ax.set_xlim(0, 11); ax.set_ylim(0, 4.3)
    boxes = [("1  Start pose", "arm home,\ngripper open", 0.15, 2.95, "#e8eef7"), ("2  Workspace scan", "6 recorded camera poses;\nfused point cloud", 2.35, 2.95, "#e8eef7"),
             ("3  Colour localisation", "colour regions, table plane,\nclusters: cable position", 4.55, 2.95, "#e8eef7"), ("4  Close views", "top-down and two tilted\nviews, 5 depth frames each", 6.75, 2.95, "#fdf1dd"),
             ("5  Cable centre", "colour region of each view;\nmean over the views", 8.95, 2.95, "#fdf1dd"),
             ("6  Grasp candidates", "rectangle, jaw direction,\ncrib height, pad positions", 8.95, 0.75, "#e9f5e6"), ("7  Feasibility check", "inverse kinematics, joint limits,\nstraight-line paths; flip choice", 6.75, 0.75, "#e9f5e6"),
             ("8  Approach and grasp", "pre-grasp pose, straight descent,\nclose until contact", 4.55, 0.75, "#f9e6e6"), ("9  Lift and report", "straight lift; hold cues\nrecorded; hand-off", 2.35, 0.75, "#f9e6e6")]
    for ti, st, x, y, c in boxes:
        ax.add_patch(FancyBboxPatch((x, y), 1.95, 1.05, boxstyle="round,pad=0.02,rounding_size=0.08", fc=c, ec="0.3", lw=1.2))
        ax.text(x + 0.975, y + 0.82, ti, ha="center", va="center", fontsize=9.5, weight="bold"); ax.text(x + 0.975, y + 0.38, st, ha="center", va="center", fontsize=8)
    for i in range(4):
        ax.annotate("", xy=(2.35 + 2.2 * i - 0.05, 3.475), xytext=(0.15 + 2.2 * i + 1.97, 3.475), arrowprops=dict(arrowstyle="-|>", lw=1.4))
    ax.annotate("", xy=(9.925, 1.82), xytext=(9.925, 2.93), arrowprops=dict(arrowstyle="-|>", lw=1.4))
    for i in range(3):
        ax.annotate("", xy=(6.75 + 1.97 - 2.2 * i - 2.2 + 2.2 + 0.0, 1.275), xytext=(8.95 - 2.2 * i - 0.03, 1.275), arrowprops=dict(arrowstyle="-|>", lw=1.4))
    for i, (lab, c) in enumerate((("localisation (whole workspace)", "#e8eef7"), ("close-view refinement (one cable)", "#fdf1dd"), ("grasp planning", "#e9f5e6"), ("execution", "#f9e6e6"))):
        ax.add_patch(FancyBboxPatch((0.4 + 2.7 * i, 0.12), 0.3, 0.22, boxstyle="round,pad=0.01", fc=c, ec="0.3")); ax.text(0.8 + 2.7 * i, 0.23, lab, va="center", fontsize=8)
    fig.tight_layout(); fig.savefig(OUT / "fig_pipeline_flowchart.png", dpi=200); plt.close(fig)


if __name__ == "__main__":
    for step in (sys.argv[1:] or ["colour", "accuracy", "sequence", "flow"]):
        globals()[step]()
        print("done:", step)
