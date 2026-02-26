"""
plot_results.py — visualise sensor detections, ground truth and fused tracks.

Run from the project root after generating data and running the fusion:
  python data/generate_data.py
  ./build/sensor_fusion          (or build/Debug/sensor_fusion.exe on Windows)
  python tools/plot_results.py

Requires: matplotlib (pip install matplotlib)
"""

import csv
import os
import sys
import math

try:
    import matplotlib.pyplot as plt
    import matplotlib.patches as mpatches
except ImportError:
    print("matplotlib not found.  Install it with:  pip install matplotlib")
    sys.exit(1)

# ── load a CSV ────────────────────────────────────────────────────────────────
def load_csv(path):
    if not os.path.exists(path):
        print(f"File not found: {path}")
        return []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        return list(reader)

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

gt    = load_csv(os.path.join(root, "data",   "ground_truth.csv"))
cam   = load_csv(os.path.join(root, "data",   "camera.csv"))
rad   = load_csv(os.path.join(root, "data",   "radar.csv"))
ult   = load_csv(os.path.join(root, "data",   "ultrasonic.csv"))
fused = load_csv(os.path.join(root, "output", "fused.csv"))

if not gt:
    print("No data found.  Run  python data/generate_data.py  first.")
    sys.exit(1)

# ── helper: split rows by object/track id ────────────────────────────────────
def by_id(rows, id_col, x_col, y_col):
    groups = {}
    for r in rows:
        k = r[id_col]
        groups.setdefault(k, ([], []))
        try:
            groups[k][0].append(float(r[x_col]))
            groups[k][1].append(float(r[y_col]))
        except (ValueError, KeyError):
            pass
    return groups

gt_groups  = by_id(gt,    "object_id", "x",  "y")
cam_groups = by_id(cam,   "object_id", "x",  "y")
rad_groups = by_id(rad,   "object_id", "x",  "y")
ult_groups = by_id(ult,   "object_id", "x",  "y")
fus_groups = by_id(fused, "track_id",  "x",  "y")

# ── compute per-sensor RMSE vs ground truth ───────────────────────────────────
def compute_rmse(sensor_rows, gt_rows, x_col="x", y_col="y"):
    """Very simple RMSE: match rows by timestamp and object_id."""
    gt_index = {}
    for r in gt_rows:
        key = (r["timestamp"], r["object_id"])
        gt_index[key] = (float(r["x"]), float(r["y"]))

    sq_errs = []
    for r in sensor_rows:
        key = (r["timestamp"], r["object_id"])
        if key in gt_index:
            gx, gy = gt_index[key]
            dx = float(r[x_col]) - gx
            dy = float(r[y_col]) - gy
            sq_errs.append(dx*dx + dy*dy)

    if not sq_errs:
        return float("nan")
    return math.sqrt(sum(sq_errs) / len(sq_errs))

rmse_cam = compute_rmse(cam, gt)
rmse_rad = compute_rmse(rad, gt)
rmse_ult = compute_rmse(ult, gt)

print(f"RMSE camera   : {rmse_cam:.4f} m")
print(f"RMSE radar    : {rmse_rad:.4f} m")
print(f"RMSE ultrasonic: {rmse_ult:.4f} m")

# ── plot ──────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(1, 2, figsize=(14, 6))
fig.suptitle("Sensor Fusion — Camera + Radar + Ultrasonic", fontsize=13)

OBJ_COLORS = ["steelblue", "darkorange"]

# Left plot: individual sensor detections + ground truth
ax = axes[0]
ax.set_title("Raw sensor detections vs Ground Truth")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")

for i, (oid, (xs, ys)) in enumerate(sorted(gt_groups.items())):
    c = OBJ_COLORS[int(oid) % len(OBJ_COLORS)]
    ax.plot(xs, ys, "-", color=c, linewidth=2, label=f"GT obj {oid}")

for oid, (xs, ys) in sorted(cam_groups.items()):
    ax.scatter(xs, ys, s=6, alpha=0.5, color="green", marker="o")
for oid, (xs, ys) in sorted(rad_groups.items()):
    ax.scatter(xs, ys, s=10, alpha=0.4, color="red",   marker="^")
for oid, (xs, ys) in sorted(ult_groups.items()):
    ax.scatter(xs, ys, s=10, alpha=0.4, color="purple",marker="s")

handles = [
    mpatches.Patch(color="steelblue",  label="GT obj 0"),
    mpatches.Patch(color="darkorange", label="GT obj 1"),
    plt.Line2D([0],[0], marker="o", color="w", markerfacecolor="green",
               markersize=6, label=f"Camera  (RMSE={rmse_cam:.2f} m)"),
    plt.Line2D([0],[0], marker="^", color="w", markerfacecolor="red",
               markersize=7, label=f"Radar   (RMSE={rmse_rad:.2f} m)"),
    plt.Line2D([0],[0], marker="s", color="w", markerfacecolor="purple",
               markersize=7, label=f"Ultrasonic (RMSE={rmse_ult:.2f} m)"),
]
ax.legend(handles=handles, fontsize=8)
ax.grid(True, alpha=0.3)

# Right plot: fused tracks + ground truth
ax2 = axes[1]
ax2.set_title("Fused tracks vs Ground Truth")
ax2.set_xlabel("x [m]")
ax2.set_ylabel("y [m]")

for i, (oid, (xs, ys)) in enumerate(sorted(gt_groups.items())):
    c = OBJ_COLORS[int(oid) % len(OBJ_COLORS)]
    ax2.plot(xs, ys, "-", color=c, linewidth=2, alpha=0.6, label=f"GT obj {oid}")

for tid, (xs, ys) in sorted(fus_groups.items()):
    ax2.plot(xs, ys, "--", linewidth=1.5, label=f"Track {tid}")

ax2.legend(fontsize=8)
ax2.grid(True, alpha=0.3)

plt.tight_layout()
out_path = os.path.join(root, "output", "fusion_plot.png")
os.makedirs(os.path.dirname(out_path), exist_ok=True)
plt.savefig(out_path, dpi=150)
print(f"\nPlot saved to {out_path}")
plt.show()
