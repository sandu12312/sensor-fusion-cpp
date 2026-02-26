"""
generate_data.py — simulate camera, radar and ultrasonic detections.

Scenario
--------
Two objects moving with constant velocity in 2D:
  Object 0: starts at (0, 0),  velocity ( 2.0,  0.5) m/s
  Object 1: starts at (15, 5), velocity (-1.5,  0.3) m/s

Sensors (all placed at the origin, facing outwards)
  Camera:     10 Hz, position noise std = 0.30 m
  Radar:       5 Hz, position noise std = 0.80 m, velocity noise std = 0.30 m/s
  Ultrasonic:  5 Hz, position noise std = 1.50 m, max range = 12 m

Output files (same directory as this script)
  ground_truth.csv   — noiseless reference for evaluation
  camera.csv
  radar.csv
  ultrasonic.csv
"""

import csv
import os
import math
import random

# ── simulation parameters ───────────────────────────────────────────────────
RANDOM_SEED  = 42
DURATION     = 5.0   # seconds
CAMERA_DT    = 0.10  # 10 Hz
RADAR_DT     = 0.20  #  5 Hz
ULTRASONIC_DT= 0.20  #  5 Hz
ULTRASONIC_MAX_RANGE = 12.0  # metres

OBJECTS = [
    {"id": 0, "x0":  0.0, "y0": 0.0, "vx":  2.0, "vy": 0.5},
    {"id": 1, "x0": 15.0, "y0": 5.0, "vx": -1.5, "vy": 0.3},
]

CAMERA_POS_STD     = 0.30
RADAR_POS_STD      = 0.80
RADAR_VEL_STD      = 0.30
ULTRASONIC_POS_STD = 1.50

# ── helpers ──────────────────────────────────────────────────────────────────
random.seed(RANDOM_SEED)

def randn(std):
    """Return one sample from N(0, std²) using Box-Muller."""
    import math, random
    u = random.random() or 1e-9
    v = random.random() or 1e-9
    return std * math.sqrt(-2.0 * math.log(u)) * math.cos(2.0 * math.pi * v)

def true_pos(obj, t):
    x = obj["x0"] + obj["vx"] * t
    y = obj["y0"] + obj["vy"] * t
    return x, y

def write_csv(path, header, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)

# ── generate ground truth ────────────────────────────────────────────────────
gt_rows = []
t = 0.0
while t <= DURATION + 1e-9:
    for obj in OBJECTS:
        x, y = true_pos(obj, t)
        gt_rows.append([round(t, 4), obj["id"], round(x, 6), round(y, 6),
                         obj["vx"], obj["vy"]])
    t += CAMERA_DT   # sample at camera rate for dense ground truth

# ── generate camera detections ───────────────────────────────────────────────
cam_rows = []
t = 0.0
while t <= DURATION + 1e-9:
    for obj in OBJECTS:
        x, y = true_pos(obj, t)
        cam_rows.append([round(t, 4), obj["id"],
                          round(x + randn(CAMERA_POS_STD), 4),
                          round(y + randn(CAMERA_POS_STD), 4)])
    t += CAMERA_DT

# ── generate radar detections ────────────────────────────────────────────────
rad_rows = []
t = 0.0
while t <= DURATION + 1e-9:
    for obj in OBJECTS:
        x, y = true_pos(obj, t)
        rad_rows.append([round(t, 4), obj["id"],
                          round(x + randn(RADAR_POS_STD), 4),
                          round(y + randn(RADAR_POS_STD), 4),
                          round(obj["vx"] + randn(RADAR_VEL_STD), 4),
                          round(obj["vy"] + randn(RADAR_VEL_STD), 4)])
    t += RADAR_DT

# ── generate ultrasonic detections (range-gated) ────────────────────────────
ult_rows = []
t = 0.0
while t <= DURATION + 1e-9:
    for obj in OBJECTS:
        x, y = true_pos(obj, t)
        dist = math.sqrt(x * x + y * y)
        if dist <= ULTRASONIC_MAX_RANGE:
            ult_rows.append([round(t, 4), obj["id"],
                              round(x + randn(ULTRASONIC_POS_STD), 4),
                              round(y + randn(ULTRASONIC_POS_STD), 4)])
    t += ULTRASONIC_DT

# ── write files ───────────────────────────────────────────────────────────────
out_dir = os.path.dirname(os.path.abspath(__file__))

write_csv(os.path.join(out_dir, "ground_truth.csv"),
          ["timestamp", "object_id", "x", "y", "vx", "vy"], gt_rows)

write_csv(os.path.join(out_dir, "camera.csv"),
          ["timestamp", "object_id", "x", "y"], cam_rows)

write_csv(os.path.join(out_dir, "radar.csv"),
          ["timestamp", "object_id", "x", "y", "vx", "vy"], rad_rows)

write_csv(os.path.join(out_dir, "ultrasonic.csv"),
          ["timestamp", "object_id", "x", "y"], ult_rows)

print(f"Generated {len(gt_rows)} ground-truth records")
print(f"Generated {len(cam_rows)} camera detections  (10 Hz, std={CAMERA_POS_STD} m)")
print(f"Generated {len(rad_rows)} radar detections   ( 5 Hz, pos std={RADAR_POS_STD} m)")
print(f"Generated {len(ult_rows)} ultrasonic detections ( 5 Hz, std={ULTRASONIC_POS_STD} m, range≤{ULTRASONIC_MAX_RANGE} m)")
