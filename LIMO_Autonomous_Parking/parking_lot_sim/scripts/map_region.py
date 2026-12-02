#!/usr/bin/env python3
"""Show free / occupied / unknown cells in a region of a saved mission map.

Works with v0.7.4 run folders. The mission saves `parking_map.pgm/.yaml` at the
end of every run, and `first_lap_map.pgm/.yaml` after lap one in
`course_mode:=two_lap`. By default the first-lap map is used when it exists,
otherwise the end-of-run map; choose explicitly with --map.

Usage:
  python3 map_region.py <run-directory> [--map parking_map|first_lap_map]
                        [--x X0 X1] [--y Y0 Y1] [--label TEXT] [--out file.png]

Cell values written by parking_mission.save_map():
  254 = free      (log-odds <= -2)
    0 = occupied  (log-odds >= +4)
  205 = unknown   (never observed, or evidence between -1 and +3)
Each lidar beam gives -2 to every cell it passes through and +5 to the cell it
hits, with the log-odds capped at +/-16 (parking_core.py).
"""
import argparse
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch, Rectangle

FREE, OCC = 254, 0
MAP_NAMES = ("first_lap_map", "parking_map")


def pick_map(run, name):
    if name:
        if not (run/f"{name}.pgm").is_file():
            raise SystemExit(f"{run/name}.pgm not found")
        return name
    for candidate in MAP_NAMES:
        if (run/f"{candidate}.pgm").is_file() and (run/f"{candidate}.yaml").is_file():
            return candidate
    raise SystemExit(f"No saved map in {run} (expected parking_map.pgm or first_lap_map.pgm)")


def read_pgm(path):
    """Read a binary P5 PGM, tolerating comment lines and any whitespace layout."""
    raw = path.read_bytes()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while raw[pos:pos+1].isspace():
            pos += 1
        if raw[pos:pos+1] == b"#":
            pos = raw.index(b"\n", pos)+1
            continue
        end = pos
        while not raw[end:end+1].isspace():
            end += 1
        tokens.append(raw[pos:end])
        pos = end
    if tokens[0] != b"P5":
        raise SystemExit(f"{path} is not a binary (P5) PGM")
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise SystemExit(f"{path}: 16-bit PGM not supported")
    pixels = np.frombuffer(raw[pos+1:pos+1+w*h], np.uint8)
    if pixels.size != w*h:
        raise SystemExit(f"{path}: expected {w*h} pixels, found {pixels.size}")
    return pixels.reshape(h, w)


def load(run, name):
    meta = {}
    for line in (run/f"{name}.yaml").read_text().splitlines():
        if ":" in line:
            key, value = line.split(":", 1)
            meta[key.strip()] = value.strip()
    res = float(meta["resolution"])
    ox, oy = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
    # PGM row 0 is the top of the image; flip so row 0 is the map's lowest y.
    img = read_pgm(run/f"{name}.pgm")[::-1]
    return img, res, ox, oy


def classify(img):
    cls = np.full(img.shape, 1)          # 1 = unknown
    cls[img == FREE], cls[img == OCC] = 0, 2
    return cls


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path, help="run directory printed by the launcher")
    ap.add_argument("--map", choices=MAP_NAMES, help="which saved map to read (default: auto)")
    ap.add_argument("--x", type=float, nargs=2, metavar=("X0", "X1"), help="region x range in map metres")
    ap.add_argument("--y", type=float, nargs=2, metavar=("Y0", "Y1"), help="region y range in map metres")
    ap.add_argument("--label", default="", help="run description shown in the figure title")
    ap.add_argument("--out", type=Path, help="output PNG (default: <run>/<map>_region.png)")
    a = ap.parse_args()

    name = pick_map(a.run, a.map)
    img, res, ox, oy = load(a.run, name)
    h, w = img.shape
    x0, x1 = sorted(a.x) if a.x else (ox, ox+w*res)
    y0, y1 = sorted(a.y) if a.y else (oy, oy+h*res)
    c0 = max(0, int(np.floor((x0-ox)/res))); c1 = min(w, int(np.ceil((x1-ox)/res)))
    r0 = max(0, int(np.floor((y0-oy)/res))); r1 = min(h, int(np.ceil((y1-oy)/res)))
    if c1 <= c0 or r1 <= r0:
        raise SystemExit(f"Region is outside the map (map spans x {ox:.2f}..{ox+w*res:.2f}, "
                         f"y {oy:.2f}..{oy+h*res:.2f} m)")

    crop = img[r0:r1, c0:c1]
    cls = classify(crop)
    n = crop.size
    counts = {k: int((cls == i).sum()) for i, k in enumerate(("free", "unknown", "occupied"))}
    ext = (ox+c0*res, ox+c1*res, oy+r0*res, oy+r1*res)
    # Crop origin in PGM pixel coordinates (column, row from the image's top-left),
    # so anyone can reproduce the crop in an image viewer.
    pgm_col, pgm_row = c0, h-r1

    title_map = "first-lap map" if name == "first_lap_map" else "end-of-run map"
    fig, (ov, ax) = plt.subplots(1, 2, figsize=(15, 5.8), gridspec_kw={"width_ratios": [1, 1.6]})
    cmap = ListedColormap(["#f4f1ea", "#9aa0a6", "#1d1d1f"])   # free, unknown, occupied
    ov.imshow(classify(img), cmap=cmap, vmin=0, vmax=2, origin="lower", interpolation="nearest",
              extent=(ox, ox+w*res, oy, oy+h*res))
    ov.add_patch(Rectangle((ext[0], ext[2]), ext[1]-ext[0], ext[3]-ext[2], fill=False, ec="#d93025", lw=2))
    ov.set_title(f"Whole {title_map} (red box = area on the right)")
    ov.set_xlabel("x (m)"); ov.set_ylabel("y (m)")
    ax.imshow(cls, cmap=cmap, vmin=0, vmax=2, origin="lower", interpolation="nearest", extent=ext)
    if crop.shape[1] <= 160:
        for xv in np.arange(ext[0], ext[1]+1e-9, res): ax.axvline(xv, color="white", lw=0.25)
        for yv in np.arange(ext[2], ext[3]+1e-9, res): ax.axhline(yv, color="white", lw=0.25)
    ax.set_title(f"Zoomed area: {crop.shape[1]} x {crop.shape[0]} cells at {res:.2f} m")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.legend(handles=[
        Patch(fc="#f4f1ea", ec="#999", label=f"Free  {counts['free']} ({100*counts['free']/n:.1f}%)"),
        Patch(fc="#1d1d1f", label=f"Occupied  {counts['occupied']} ({100*counts['occupied']/n:.1f}%)"),
        Patch(fc="#9aa0a6", label=f"Unknown  {counts['unknown']} ({100*counts['unknown']/n:.1f}%)")],
        loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=3, frameon=False)
    suptitle = f"{name}.pgm" + (f" | {a.label}" if a.label else "")
    fig.suptitle(suptitle, fontsize=11)
    fig.text(0.01, 0.01,
             f"Crop: x {ext[0]:.2f}..{ext[1]:.2f} m, y {ext[2]:.2f}..{ext[3]:.2f} m "
             f"(PGM pixel origin col {pgm_col}, row {pgm_row}). "
             "Lidar update: -2 per cell a beam passes through, +5 for the cell it hits, capped at +/-16. "
             "Free <= -2, occupied >= +4, otherwise unknown.", fontsize=7.5, color="#555")
    fig.tight_layout(rect=(0, 0.03, 1, 0.97))
    out = a.out or a.run/f"{name}_region.png"
    fig.savefig(out, dpi=170)

    print(f"Map: {a.run/name}.pgm ({w} x {h} cells at {res:.2f} m)")
    print(f"Region x {ext[0]:.2f}..{ext[1]:.2f} m, y {ext[2]:.2f}..{ext[3]:.2f} m, {n} cells "
          f"(PGM pixel origin col {pgm_col}, row {pgm_row})")
    for k in ("free", "occupied", "unknown"):
        print(f"  {k:9s} {counts[k]:6d}  ({100*counts[k]/n:.1f}%)")
    print(f"Saved {out}")


if __name__ == "__main__":
    main()
