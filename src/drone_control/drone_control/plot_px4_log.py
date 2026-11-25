#!/usr/bin/env python3
import argparse, csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

p = argparse.ArgumentParser()
p.add_argument("csv_file")
args = p.parse_args()
path = Path(args.csv_file)
with path.open() as f: rows = list(csv.DictReader(f))
if not rows: raise RuntimeError("CSV is empty")
def c(k): return np.array([float(r[k]) for r in rows])
t = c("time_s")
out = path.parent / (path.stem + "_plots")
out.mkdir(exist_ok=True)
axes = "xyz"

fig, axs = plt.subplots(3,1,figsize=(12,9),sharex=True)
for i, ax in enumerate(axs):
    ax.plot(t,c(f"ad_{axes[i]}"),"--",label="feedforward desired")
    ax.plot(t,c(f"acmd_{axes[i]}"),label="acceleration command")
    ax.plot(t,c(f"ameas_{axes[i]}"),label="measured estimate",alpha=.7)
    ax.set_ylabel(f"a{axes[i]} (m/s²)"); ax.grid(); ax.legend()
axs[-1].set_xlabel("Time (s)"); fig.suptitle("Acceleration")
fig.tight_layout(); fig.savefig(out/"acceleration.png",dpi=160); plt.close(fig)

for kind, unit in [("p","m"),("v","m/s")]:
    fig, axs = plt.subplots(3,1,figsize=(12,9),sharex=True)
    for i, ax in enumerate(axs):
        ax.plot(t,c(f"{kind}d_{axes[i]}"),"--",label="desired")
        ax.plot(t,c(f"{kind}_{axes[i]}"),label="actual")
        ax.set_ylabel(f"{kind}{axes[i]} ({unit})"); ax.grid(); ax.legend()
    axs[-1].set_xlabel("Time (s)"); fig.suptitle("Position" if kind=="p" else "Velocity")
    fig.tight_layout(); fig.savefig(out/f"{kind}_tracking.png",dpi=160); plt.close(fig)

fig, ax = plt.subplots(figsize=(12,5))
for a in axes: ax.plot(t,c(f"error_{a}"),label=f"e{a}")
ax.set_xlabel("Time (s)"); ax.set_ylabel("Position error (m)")
ax.set_title("Position tracking error"); ax.grid(); ax.legend()
fig.tight_layout(); fig.savefig(out/"position_error.png",dpi=160); plt.close(fig)

fig, axs = plt.subplots(3,1,figsize=(12,9),sharex=True)
axs[0].plot(t,np.rad2deg(c("roll_d_rad"))); axs[0].set_ylabel("Roll (deg)")
axs[1].plot(t,np.rad2deg(c("pitch_d_rad"))); axs[1].set_ylabel("Pitch (deg)")
axs[2].plot(t,c("thrust_est_N"),label="estimated thrust")
axs[2].axhline(40,ls="--",label="40 N limit"); axs[2].set_ylabel("Thrust (N)")
axs[2].set_xlabel("Time (s)")
for ax in axs: ax.grid(); ax.legend()
fig.tight_layout(); fig.savefig(out/"attitude_thrust.png",dpi=160); plt.close(fig)
print("Saved plots to", out.resolve())
