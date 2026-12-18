# Appendix figures: grasp (plan overlay + after lift) and insertion frames, per connector
import io, subprocess
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.image import imread

names = {"aux": "Audio", "usb_a": "USB-A", "power": "Power"}

# grasp: planned pads on the close view, and the scene after the lift (final-configuration run)
fig, axs = plt.subplots(3, 2, figsize=(7.2, 8))
for row, c in zip(axs, ["aux", "usb_a", "power"]):
    row[0].imshow(imread(f"Grasp/plots/grasp_overlays/run194305_{c}_plan_grasp_overlay.png"))
    row[1].imshow(imread(f"Grasp/images/run_screenshots/run194305_{c}_05_after_grasp.png"))
    row[0].set_title(f"{names[c]}: planned grasp", fontsize=10)
    row[1].set_title(f"{names[c]}: after the lift", fontsize=10)
    for a in row: a.axis("off")
fig.tight_layout()
fig.savefig("images/fig_app_grasp_per_cable.png", dpi=200)

# insertion: four wrist-camera frames per connector, cropped to the board
runs = {"aux": "180507_aux_REACHED_SEATED_VIEW", "usb": "181020_usb_REACHED_SEATED_VIEW",
        "power": "180238_power_REACHED_SEATED_VIEW"}
fracs = [0.02, 0.4, 0.62, 0.8]
fig, axs = plt.subplots(3, 4, figsize=(7.2, 4.4))
for row, (w, folder) in zip(axs, runs.items()):
    v = f"Insertion/evaluated_runs/{folder}/videos/servo.mp4"
    dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration",
                                "-of", "csv=p=0", v], capture_output=True, text=True).stdout)
    for a, fr in zip(row, fracs):
        png = subprocess.run(["ffmpeg", "-v", "error", "-ss", str(fr * dur), "-i", v, "-frames:v", "1",
                              "-f", "image2pipe", "-vcodec", "png", "-"], capture_output=True).stdout
        a.imshow(imread(io.BytesIO(png))[170:480, 150:650]); a.axis("off")
    row[0].set_title({"aux": "Audio", "usb": "USB-A", "power": "Power"}[w], fontsize=10, loc="left")
fig.tight_layout()
fig.savefig("images/fig_app_insertion_per_cable.png", dpi=200)
