"""Contact sheet of every printed part render."""
import sys
from pathlib import Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt, matplotlib.image as mpimg
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import model
R = HERE.parent / "renders"
keys = list(model.PRINTED)
fig, axs = plt.subplots(4, 4, figsize=(16, 14), dpi=110)
for ax in axs.ravel(): ax.axis("off")
for ax, k in zip(axs.ravel(), keys):
    ax.imshow(mpimg.imread(R / f"part_{k}.png")); ax.set_title(k, fontsize=9)
fig.tight_layout(); fig.savefig(R / "printed_parts_sheet.png", bbox_inches="tight"); print("ok")
