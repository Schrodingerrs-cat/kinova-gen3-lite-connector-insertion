# setup figure: CAD of the cell, fixture with three plugs, socket board
from PIL import Image
import matplotlib.pyplot as plt
cad = Image.open('../../Media/RL/run_20261120_220000_cad_scene_check/screenshots/overview.png').crop((165, 260, 575, 740))
from PIL import ImageFilter
crib = Image.open('images/setup_crib_home_view.png').crop((240, 205, 460, 305))
crib = crib.resize((crib.width * 4, crib.height * 4), Image.LANCZOS).filter(ImageFilter.UnsharpMask(radius=3, percent=120, threshold=2))
board = Image.open('Insertion/evaluated_runs/194420_power_REACHED_SEATED_VIEW/screenshots/first.png').crop((282, 190, 648, 470))
fig = plt.figure(figsize=(10, 4.2))
gs = fig.add_gridspec(2, 3, width_ratios=[1.05, 1, 1], height_ratios=[1, 1.35], wspace=0.04, hspace=0.18)
ax = fig.add_subplot(gs[:, 0]); ax.imshow(cad); ax.set_title('(a) CAD of the work cell', fontsize=11)
ax = fig.add_subplot(gs[0, 1:]); ax.imshow(crib); ax.set_title('(b) Connector fixture: USB-A (green), power (blue), audio (pink)', fontsize=10)
ax = fig.add_subplot(gs[1, 1:]); ax.imshow(board); ax.set_title('(c) Socket board with the three sockets and markers', fontsize=10)
for a in fig.axes: a.axis('off')
fig.savefig('images/setup_composite.png', dpi=200, bbox_inches='tight')
