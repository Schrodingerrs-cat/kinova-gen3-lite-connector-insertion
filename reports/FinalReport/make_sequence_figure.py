# Wrist-camera frames of one power attempt at four moments, cropped to the board (no bystanders)
import subprocess, io
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.image import imread

video = "Insertion/evaluated_runs/180238_power_REACHED_SEATED_VIEW/videos/servo.mp4"
frames = [(0.5, "(a) Start of pre-insertion (marker green, goal red)"), (10, "(b) Entrance stage, approaching"),
          (17.5, "(c) Entrance, close to the socket"), (22, "(d) Plug at the socket, late seated stage")]
fig, axs = plt.subplots(2, 2, figsize=(7, 4.6))
for ax, (t, title) in zip(axs.flat, frames):
    png = subprocess.run(["ffmpeg", "-v", "error", "-ss", str(t), "-i", video, "-frames:v", "1",
                          "-f", "image2pipe", "-vcodec", "png", "-"], capture_output=True).stdout
    img = imread(io.BytesIO(png))[170:480, 150:650]
    ax.imshow(img); ax.set_title(title, fontsize=10); ax.axis("off")
fig.tight_layout()
fig.savefig("images/fig_insertion_sequence.png", dpi=200)
