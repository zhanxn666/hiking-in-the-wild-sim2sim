#!/usr/bin/env python3
"""
Plot debug CSV logs from H1 sim2sim controller.
Usage:
    python3 plot_debug.py <path_to_csv>
    python3 plot_debug.py  # uses the newest CSV in logs/
"""
import sys
import os
import glob
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# ── find CSV ──────────────────────────────────────────────
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")

if len(sys.argv) > 1:
    csv_path = sys.argv[1]
else:
    csvs = sorted(glob.glob(os.path.join(LOG_DIR, "debug_*.csv")))
    if not csvs:
        print(f"No CSV found in {LOG_DIR}")
        sys.exit(1)
    csv_path = csvs[-1]
    print(f"Using: {csv_path}")

df = pd.read_csv(csv_path)

# ── detect walking onset (first time ly > 0.3) ────────────
walk_start = df[df["ly"] > 0.3].index.min()
if pd.isna(walk_start):
    walk_start = len(df)
print(f"Walking onset: step {walk_start}")

# ── plot setup ─────────────────────────────────────────────
fig, axes = plt.subplots(4, 2, figsize=(18, 14))
fig.suptitle(f"H1 Sim2Sim Debug  —  {os.path.basename(csv_path)}", fontsize=13, fontweight="bold")

# ── Row 0: Joystick & Gravity ─────────────────────────────
ax = axes[0, 0]
ax.plot(df["step"], df["ly"], label="ly (fwd cmd)", linewidth=1.2)
ax.plot(df["step"], df["lx"], label="lx (lat cmd)", linewidth=1.2)
ax.plot(df["step"], df["rx"], label="rx (yaw cmd)", linewidth=1.2)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5, label="walk start")
ax.set_ylabel("Joystick")
ax.set_title("Joystick Commands")
ax.legend(fontsize=7, loc="upper left")
ax.grid(True, alpha=0.3)

ax = axes[0, 1]
ax.plot(df["step"], df["grav_x"], label="grav_x (fwd+)", linewidth=1.2)
ax.plot(df["step"], df["grav_y"], label="grav_y (left+)", linewidth=1.2)
ax.plot(df["step"], df["grav_z"], label="grav_z (up+)", linewidth=1.2)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5)
ax.axhline(0, color="gray", linestyle=":", alpha=0.5)
ax.set_ylabel("Projected Gravity")
ax.set_title("Gravity Vector in Body Frame")
ax.legend(fontsize=7)
ax.grid(True, alpha=0.3)

# ── Row 1: Hip Pitch & Knee Actions ────────────────────────
ax = axes[1, 0]
ax.plot(df["step"], df["act_hip_pitch_L"], label="L hip pitch", linewidth=1.0)
ax.plot(df["step"], df["act_hip_pitch_R"], label="R hip pitch", linewidth=1.0)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5)
ax.set_ylabel("Action (rad)")
ax.set_title("Hip Pitch Actions  [idx 7,8]")
ax.legend(fontsize=7)
ax.grid(True, alpha=0.3)

ax = axes[1, 1]
ax.plot(df["step"], df["act_knee_L"], label="L knee action", linewidth=1.0)
ax.plot(df["step"], df["act_knee_R"], label="R knee action", linewidth=1.0)
ax.plot(df["step"], df["jpos_knee_L"], label="L knee pos", linewidth=1.0, linestyle="--", alpha=0.6)
ax.plot(df["step"], df["jpos_knee_R"], label="R knee pos", linewidth=1.0, linestyle="--", alpha=0.6)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5)
ax.set_ylabel("Action / Position (rad)")
ax.set_title("Knee Actions & Positions  [idx 11,12]")
ax.legend(fontsize=7)
ax.grid(True, alpha=0.3)

# ── Row 2: Ankle & Yaw Actions ─────────────────────────────
ax = axes[2, 0]
ax.plot(df["step"], df["act_ankle_L"], label="L ankle action", linewidth=1.0)
ax.plot(df["step"], df["act_ankle_R"], label="R ankle action", linewidth=1.0)
ax.plot(df["step"], df["jpos_ankle_L"], label="L ankle pos", linewidth=1.0, linestyle="--", alpha=0.6)
ax.plot(df["step"], df["jpos_ankle_R"], label="R ankle pos", linewidth=1.0, linestyle="--", alpha=0.6)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5)
ax.set_ylabel("Action / Position (rad)")
ax.set_title("Ankle Actions & Positions  [idx 15,16]")
ax.legend(fontsize=7)
ax.grid(True, alpha=0.3)

ax = axes[2, 1]
ax.plot(df["step"], df["act_yaw_L"], label="L hip yaw", linewidth=1.0)
ax.plot(df["step"], df["act_yaw_R"], label="R hip yaw", linewidth=1.0)
ax.plot(df["step"], df["act_torso"], label="torso", linewidth=1.0)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5)
ax.set_ylabel("Action (rad)")
ax.set_title("Yaw & Torso Actions  [idx 0,1,2]")
ax.legend(fontsize=7)
ax.grid(True, alpha=0.3)

# ── Row 3: Arm Actions ─────────────────────────────────────
ax = axes[3, 0]
ax.plot(df["step"], df["act_shld_pitch_L"], label="L shld pitch", linewidth=1.0)
ax.plot(df["step"], df["act_shld_pitch_R"], label="R shld pitch", linewidth=1.0)
ax.plot(df["step"], df["act_shld_roll_L"], label="L shld roll", linewidth=1.0)
ax.plot(df["step"], df["act_shld_roll_R"], label="R shld roll", linewidth=1.0)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5)
ax.set_ylabel("Action (rad)")
ax.set_title("Shoulder Actions  [idx 5,6,9,10]")
ax.legend(fontsize=7)
ax.grid(True, alpha=0.3)

ax = axes[3, 1]
ax.plot(df["step"], df["act_shld_yaw_L"], label="L shld yaw", linewidth=1.0)
ax.plot(df["step"], df["act_shld_yaw_R"], label="R shld yaw", linewidth=1.0)
ax.plot(df["step"], df["act_elbow_L"], label="L elbow", linewidth=1.0)
ax.plot(df["step"], df["act_elbow_R"], label="R elbow", linewidth=1.0)
ax.axvline(walk_start, color="red", linestyle="--", alpha=0.5)
ax.set_ylabel("Action (rad)")
ax.set_title("Yaw & Elbow Actions  [idx 13,14,17,18]")
ax.legend(fontsize=7)
ax.grid(True, alpha=0.3)

plt.tight_layout()
out_png = csv_path.replace(".csv", ".png")
plt.savefig(out_png, dpi=150, bbox_inches="tight")
print(f"Saved: {out_png}")
plt.show()
