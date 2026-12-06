"""Point-cloud pictures of the colour flow, drawn the way the camera sees the crib: base y runs right to left (USB left, aux right), base x is up. mm, base frame.
scan_cloud: the merged scan around the crib and where the scan put the cable. plan_cloud: the close-view points around the grasp and the planned pads (top view + a side slice along the jaw)."""
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

from .pads import box  # noqa: E402

DOT = dict(green="lime", red="red", pink="hotpink", blue="deepskyblue")      # a cable's colour as drawn (pink: the old aux sticker)
ZMIN, ZMAX = -45, 35                                           # table at about -41 mm, plug tops up to about +30 mm


def _crop(P, x0, x1, y0, y1, n=60000):
    P = P[(P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1)]
    return P[np.random.default_rng(0).choice(len(P), n, replace=False)] if len(P) > n else P


def _top(ax, P, xlim, ylim):
    sc = ax.scatter(P[:, 1], P[:, 0], c=P[:, 2], s=3, cmap="gray", vmin=ZMIN, vmax=ZMAX, linewidths=0, rasterized=True)
    ax.set_xlim(ylim[1], ylim[0])
    ax.set_ylim(*xlim)
    ax.set_aspect("equal")
    ax.set_xlabel("base y (mm), decreasing to the right")
    ax.set_ylabel("base x (mm)")
    return sc


def _finish(fig, ax_top, sc, path, title, caption):
    fig.colorbar(sc, ax=ax_top, fraction=0.046, pad=0.02).set_label("height z (mm), grey = depth points")
    fig.suptitle(title, fontsize=13)
    fig.text(0.5, 0.012, caption, ha="center", va="bottom", fontsize=10)
    fig.tight_layout(rect=(0, 0.07, 1, 0.95))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def scan_cloud(path, P, G, cluster, target, region_mm, name, colour):
    """P merged scan, G the colour points of the scan (m, base), cluster = the points of the colour cluster the scan chose (or None), target = where it put the cable (m)."""
    P, G, t = P * 1000, G * 1000, np.asarray(target) * 1000
    x0, x1, y0, y1 = region_mm
    xlim, ylim = (x0 - 25, x1 + 25), (y0 - 25, y1 + 25)
    P, G = _crop(P, *xlim, *ylim), _crop(G, *xlim, *ylim, n=20000)
    fig, (a, b) = plt.subplots(1, 2, figsize=(14, 6.4), gridspec_kw=dict(width_ratios=[1, 1.15]))
    sc = _top(a, P, xlim, ylim)
    b.scatter(P[:, 1], P[:, 2], s=2, c="0.55", linewidths=0, rasterized=True)
    for ax, i, j in ((a, 1, 0), (b, 1, 2)):
        if len(G):
            ax.scatter(G[:, i], G[:, j], s=8, c=DOT[colour], edgecolors="k", linewidths=0.2, label="all %s pixels with depth" % colour)
        if cluster is not None:
            C = cluster * 1000
            ax.scatter(C[:, i], C[:, j], s=14, c=DOT[colour], edgecolors="k", linewidths=0.6, label="the cluster the scan chose (%d points)" % len(C))
        ax.plot(t[i], t[j], "*", ms=20, mfc="yellow", mec="red", mew=1.5, label="located cable (%.0f, %.0f, %.0f) mm" % tuple(t))
    a.add_patch(Rectangle((y1, x0), y0 - y1, x1 - x0, fill=False, ec="orange", ls="--", lw=2, label="search box (cables.yaml region_mm)"))
    a.legend(loc="upper left", fontsize=8, framealpha=0.85)
    a.set_title("top view (like the camera: crib runs left-right)", fontsize=10)
    b.set_xlim(ylim[1], ylim[0])
    b.set_ylim(ZMIN, ZMAX)
    b.axhline(-12, c="orange", ls="--", lw=1)
    b.text(ylim[1] - 2, -10, "crib top about -12 mm", color="orange", fontsize=8, va="bottom")
    b.set_xlabel("base y (mm), decreasing to the right")
    b.set_ylabel("height z (mm)")
    b.set_title("side view (heights)", fontsize=10)
    return _finish(fig, a, sc, path, "Merged scan around the crib: the %s cable" % name, "The yellow star is where the plan starts from. It should sit on the %s cluster, on the cable in the photo." % colour)


def plan_cloud(path, Pc, gp, cand, finger, name, colour, support_z_m=None):
    """Pc = close-view depth points, gp = the colour points the plan used (m, base), cand = the best candidate (p, jaw, width_m), finger = (width, thickness, length) in m."""
    Pc, gp = Pc * 1000, gp * 1000
    p, gap = np.array(cand["p"]) * 1000, cand["width_m"] * 1000
    jaw = np.array(cand["jaw"])[:2] / np.linalg.norm(cand["jaw"][:2])
    perp = np.array([-jaw[1], jaw[0]])
    fw, ft, fl = (f * 1000 for f in finger)
    xlim, ylim = (p[0] - 45, p[0] + 45), (p[1] - 60, p[1] + 60)
    P = _crop(Pc, *xlim, *ylim)
    fig, (a, b) = plt.subplots(1, 2, figsize=(14, 6.4), gridspec_kw=dict(width_ratios=[1, 1.15]))
    sc = _top(a, P, xlim, ylim)
    a.scatter(gp[:, 1], gp[:, 0], s=10, c=DOT[colour], edgecolors="k", linewidths=0.3, label="%s pixels the plan used (%d points)" % (colour, len(gp)))
    for i, pad in enumerate(box(p, jaw, gap, fw, ft, p[2])):
        a.fill(pad[:, 1], pad[:, 0], fc="red", alpha=0.35, ec="red", lw=2, label="planned finger pads, to scale" if i == 0 else None)
    a.plot(p[1], p[0], "+", c="red", ms=16, mew=2.5, label="planned grasp point (TCP)")
    a.legend(loc="upper left", fontsize=8, framealpha=0.85)
    a.set_title("top view (like the camera)", fontsize=10)
    d = P[:, :2] - p[:2]
    slab = np.abs(d @ perp) < fw / 2 + 3                                   # the points between and around the pads, along the jaw
    u = d[slab] @ jaw
    b.scatter(u, P[slab, 2], s=6, c="0.4", linewidths=0, rasterized=True, label="depth points in the jaw's slice")
    g = (gp[:, :2] - p[:2]) @ perp
    b.scatter((gp[np.abs(g) < fw / 2 + 3, :2] - p[:2]) @ jaw, gp[np.abs(g) < fw / 2 + 3, 2], s=12, c=DOT[colour], edgecolors="k", linewidths=0.3, label="%s pixels in the slice" % colour)
    for i, s in enumerate((-1, 1)):
        x = s * (gap / 2 + ft / 2) - ft / 2
        b.add_patch(Rectangle((x, p[2]), ft, fl, fc="red", alpha=0.4, ec="red", lw=2, label="planned finger pads, to scale" if i == 0 else None))
    if support_z_m is not None:
        b.axhline(support_z_m * 1000, c="orange", ls="--", lw=1.5, label="crib top used (%.1f mm)" % (support_z_m * 1000))
    b.set_xlim(-45, 45)
    b.set_ylim(ZMIN, ZMAX)
    b.set_xlabel("distance along the jaw direction from the grasp point (mm)")
    b.set_ylabel("height z (mm)")
    b.set_title("side slice along the jaw: do the pads cover the plug?", fontsize=10)
    b.legend(loc="upper right", fontsize=8, framealpha=0.85)
    return _finish(fig, a, sc, path, "Close-view points and the planned grasp: the %s cable" % name,
                   "jaw %.0f deg (base frame), gap %.1f mm, TCP (%.0f, %.0f, %.0f) mm" % (np.degrees(np.arctan2(jaw[1], jaw[0])) % 180, gap, *p))
