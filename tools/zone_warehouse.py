#!/usr/bin/env python3
"""Add sorting zones (fifth tuple entry) to warehouse.csv and write a scene.

Layout of warehouse.csv: 4-wide aisles between 2-wide wall strips, in five
bands of shelving rows, with cross-aisles between the bands.

Zones proposed:
  top band      induction: in every aisle 4+ wide, the two middle columns are
                queue lanes (Q) running up to two feeding cells (F) at the
                band's top row. Robots join a lane from the cross-aisle below
                and leave a feeder into the top cross-aisle.
  other bands   dumping: in every aisle 4+ wide, both edge columns get a
                dumping cell (D) every 3 rows; the middle two columns stay
                free for traffic.
  everything else drivable gets T, so every cell in the file is tagged.

usage: zone_warehouse.py map.csv scene.json robots
"""
import csv
import json
import shutil
import sys

src, scene_path, n_robots = sys.argv[1], sys.argv[2], int(sys.argv[3])
rows = [r for r in csv.reader(open(src, newline=""))]
H = len(rows)
W = max(len(r) for r in rows)
for r in rows:
    r += [""] * (W - len(r))


def drivable(r, c):
    return rows[r][c].strip().startswith("(")


# Bands: maximal runs of rows that contain a wall gap inside the grid.
def row_has_gap(r):
    return any(not drivable(r, c) for c in range(W))


bands, r = [], 0
while r < H:
    if row_has_gap(r):
        s = r
        while r < H and row_has_gap(r):
            r += 1
        bands.append((s, r - 1))
    else:
        r += 1


def aisles(r):
    out, c = [], 0
    while c < W:
        if drivable(r, c):
            s = c
            while c < W and drivable(r, c):
                c += 1
            out.append((s, c - 1))
        else:
            c += 1
    return out


zone = {}
top, *dump_bands = bands
for a0, a1 in aisles(top[0]):
    if a1 - a0 + 1 < 4:
        continue
    mid = (a0 + a1) // 2
    for c in (mid, mid + 1):
        zone[(top[0], c)] = "F"
        for rr in range(top[0] + 1, top[1] + 1):
            zone[(rr, c)] = "Q"
for b0, b1 in dump_bands:
    for a0, a1 in aisles(b0):
        if a1 - a0 + 1 < 4:
            continue
        for rr in range(b0 + 1, b1 + 1, 3):
            zone[(rr, a0)] = "D"
            zone[(rr, a1)] = "D"


def tag(field, z):
    f = field.strip()
    parts = f[1:-1].split(",")[:4]
    return "(" + ",".join(parts + [z]) + ")"


shutil.copyfile(src, src + ".bak")
with open(src, "w", newline="") as f:
    for r in range(H):
        out = []
        for c in range(W):
            v = rows[r][c]
            if drivable(r, c):
                out.append('"' + tag(v, zone.get((r, c), "T")) + '"')
            else:
                out.append(v)
        f.write(",".join(out) + "\n")

# Scene: robots spread over the cross-aisles (plain cells), facing east.
plain = [(r, c) for r in range(H) for c in range(W)
         if drivable(r, c) and (r, c) not in zone and not row_has_gap(r)]
step = max(1, len(plain) // n_robots)
picks = plain[::step][:n_robots]
robots = [{"x": c + 0.5, "y": (H - 1 - r) + 0.5, "theta": 0.0, "radius": 0.3,
           "vmax": 2.0, "amax": 1.0, "omegamax": 1.0} for r, c in picks]
scene = {"dt": 0.04, "worlds": [{"name": "warehouse_sorting",
                                 "map": "../maps/warehouse.csv", "robots": robots}]}
json.dump(scene, open(scene_path, "w"), indent=2)

n = {k: sum(1 for v in zone.values() if v == k) for k in "FQD"}
print(f"{src}: {W} x {H}, bands {bands}")
print(f"  feeding {n['F']}, queuing {n['Q']}, dumping {n['D']}; backup {src}.bak")
print(f"{scene_path}: {len(robots)} robots on cross-aisle cells")
