# Wrist-camera images of the taught insertion views, cropped below the board's top edge (no bystanders)
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.image import imread

src = "../../Media/IBVS/poses/"
views = [("usbinsertion.png", "USB-A"), ("power_insertion.png", "Power"), ("aux_insertion point.png", "Audio")]
fig, axs = plt.subplots(1, 3, figsize=(7.2, 1.9))
for ax, (f, title) in zip(axs, views):
    img = imread(src + f)
    h = img.shape[0]
    ax.imshow(img[int(0.40 * h):, :]); ax.set_title(title, fontsize=11); ax.axis("off")
fig.tight_layout()
fig.savefig("images/fig_taught_views.png", dpi=200, bbox_inches="tight", pad_inches=0.05)
