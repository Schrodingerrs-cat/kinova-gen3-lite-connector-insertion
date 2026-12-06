"""One picture of a colour-flow (head mode) plan: the close camera view, the coloured pixels, where the scan put the cable, and the planned finger pads drawn to scale."""
import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from .color_marker import marker_mask  # noqa: E402
from .pads import box, project  # noqa: E402


def cloud_overlay(path, color, K, T_BC, g, target, cand, caption, finger_w_mm, finger_t_mm):
    """color BGR close frame, target = where the scan located the cable (m, base), cand = the best candidate of the plan. caption = the numbers, 2 lines."""
    v = dict(K=K, T_BC=T_BC)
    p = np.array(cand["p"]) * 1000
    jaw = np.array(cand["jaw"])[:2] / np.linalg.norm(cand["jaw"][:2])
    gap = cand["width_m"] * 1000
    tgt, tcp = project(np.asarray(target)[None] * 1000, v)[0], project(p[None], v)[0]
    mid = (tgt + tcp) / 2
    hw, hh = max(140, abs(tgt[0] - tcp[0]) + 90), max(105, abs(tgt[1] - tcp[1]) + 70)
    x0, x1, y0, y1 = mid[0] - hw, mid[0] + hw, mid[1] + hh, mid[1] - hh   # y0 below, y1 above: image axes point down
    fig, ax = plt.subplots(figsize=(9, 7.4))
    ax.imshow(cv2.cvtColor(color, cv2.COLOR_BGR2RGB))
    cnts = cv2.findContours(marker_mask(color, g).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    for i, c in enumerate(c for c in cnts if cv2.contourArea(c) > 20):
        ax.plot(*np.vstack([c[:, 0], c[:1, 0]]).T, "-", c="lime", lw=1.5, label="cable colour pixels" if i == 0 else None)
    ax.plot(*tgt, "o", ms=16, mfc="none", mec="yellow", mew=2.5, label="where the scan located the cable")
    for i, pad in enumerate(box(p, jaw, gap, finger_w_mm, finger_t_mm, p[2])):
        ax.plot(*project(np.vstack([pad, pad[:1]]), v).T, "-", c="red", lw=2.2, label="planned finger pads, to scale" if i == 0 else None)
    ax.plot(*tcp, "+", c="red", ms=16, mew=2.5, label="planned grasp point (TCP)")
    mm = np.linalg.norm(project(np.array([p + [10, 0, 0]]), v)[0] - tcp) / 10      # pixels per mm at the grasp height
    ax.plot([x0 + 20, x0 + 20 + 10 * mm], [y0 - 20, y0 - 20], "-", c="white", lw=4)
    ax.text(x0 + 20 + 5 * mm, y0 - 30, "10 mm", color="white", ha="center", fontsize=9, bbox=dict(fc="black", alpha=0.5, pad=1))
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.axis("off")
    ax.legend(loc="upper right", fontsize=9, framealpha=0.85)
    ax.set_title("Planned grasp on the close camera view", fontsize=13)
    fig.text(0.5, 0.015, caption, ha="center", va="bottom", fontsize=10)
    fig.tight_layout(rect=(0, 0.07, 1, 0.97))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path
