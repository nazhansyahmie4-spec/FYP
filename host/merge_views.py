"""merge_views.py - combine the front and side tracking results into one 3D dataset.

EASIEST: keep each video's output files in its own folder, named c1f, c2f, c3f (front) and
c1s, c2s, c3s (side), all inside the folder you run this from, then just run:
    python merge_views.py
For every folder it uses the *anchorfixed* points file if there is one, otherwise the plain
*points* file (add --plain to ignore the anchorfixed files). Chunks that are missing in
either view are skipped; use --chunks 2 3 to pick chunks yourself.

Other options:
  --root PATH     where the c1f / c1s ... folders are (default: current folder)
  --front/--side  give the files yourself instead (matched in chunk order)

Axes (all in mm, measured from the arm's rest position):
  X = front-view horizontal   Y = side-view horizontal (sign set by --flip-y)
  Z = up, the average of the two views' z
Writes dataset_3d.csv (one row per point that was usable in BOTH views).
"""
import argparse
import csv
import glob
import math
import os
import sys

import numpy as np


def load(path):
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        for k in ("a1", "a2", "a3", "x_mm", "z_mm"):
            try:
                r[k] = float(r[k])
            except (ValueError, TypeError):
                r[k] = float("nan")
        r["ok"] = int(float(r.get("ok") or 0))
        r["seq"] = int(float(r["seq"]))
    return rows


def find_points(folder, plain=False):
    """newest *points*anchorfixed*.csv in the folder, else the newest plain *points*.csv"""
    cands = []
    if not plain:
        cands = glob.glob(os.path.join(folder, "*points*anchorfixed*.csv"))
    if not cands:
        cands = [p for p in glob.glob(os.path.join(folder, "*points*.csv"))
                 if "anchorfixed" not in os.path.basename(p)]
    cands.sort(key=os.path.getmtime)
    if len(cands) > 1:
        print(f"note: {len(cands)} candidate files in {folder}, using the newest: "
              f"{os.path.basename(cands[-1])}")
    return cands[-1] if cands else None


def ref_means(rows):
    refs = [r for r in rows if r["label"] == "ref" and r["ok"]
            and np.isfinite(r["x_mm"]) and np.isfinite(r["z_mm"])]
    if not refs:
        return None
    return np.mean([r["x_mm"] for r in refs]), np.mean([r["z_mm"] for r in refs])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--front", nargs="+")
    ap.add_argument("--side", nargs="+")
    ap.add_argument("--root", default=".", help="folder containing c1f, c1s, ... (default: here)")
    ap.add_argument("--chunks", nargs="+", type=int, help="chunk numbers to use (default: all found)")
    ap.add_argument("--plain", action="store_true", help="ignore the *anchorfixed* files")
    ap.add_argument("--flip-y", action="store_true",
                    help="flip the sign of Y (only changes the plots' handedness)")
    ap.add_argument("--max-dz", type=float, default=3.0,
                    help="drop points where front and side z differ by more than this (mm)")
    ap.add_argument("--no-align", action="store_true",
                    help="do not shift each chunk so the reference point matches across chunks")
    ap.add_argument("--out", default="dataset_3d.csv")
    a = ap.parse_args()
    if bool(a.front) != bool(a.side):
        sys.exit("Give both --front and --side, or neither (to use the c1f/c1s... folders).")
    if not a.front:
        nums = a.chunks or range(1, 10)
        a.front, a.side = [], []
        for n in nums:
            df = os.path.join(a.root, f"c{n}f")
            ds = os.path.join(a.root, f"c{n}s")
            if not (os.path.isdir(df) and os.path.isdir(ds)):
                if a.chunks or os.path.isdir(df) or os.path.isdir(ds):
                    print(f"  chunk {n}: folder c{n}f or c{n}s not found, skipped")
                continue
            pf, ps = find_points(df, a.plain), find_points(ds, a.plain)
            if not (pf and ps):
                print(f"  chunk {n}: no points file in c{n}f or c{n}s, skipped")
                continue
            print(f"  chunk {n}: front {os.path.relpath(pf, a.root)} side {os.path.relpath(ps, a.root)}")
            a.front.append(pf)
            a.side.append(ps)
        if not a.front:
            sys.exit("No chunk folders found. Expected folders named c1f, c1s, c2f, c2s ... "
                     f"inside {os.path.abspath(a.root)}")
        chunk_ids = [int(os.path.basename(os.path.dirname(p))[1:-1]) for p in a.front]
    else:
        if len(a.front) != len(a.side):
            sys.exit("Give the same number of front and side files (one pair per chunk).")
        chunk_ids = list(range(1, len(a.front) + 1))

    sign = -1.0 if a.flip_y else 1.0
    chunks = []
    for ci, pf, ps in zip(chunk_ids, a.front, a.side):
        chunks.append((ci, load(pf), load(ps)))

    # --- align each chunk/view so the repeated reference point sits at the same place
    if not a.no_align:
        for view in (1, 2):
            means = [ref_means(c[view]) for c in chunks]
            good = [m for m in means if m is not None]
            if len(good) < 2:
                print("Alignment skipped for one view: fewer than 2 chunks have a usable ref point.")
                continue
            gx = np.mean([m[0] for m in good])
            gz = np.mean([m[1] for m in good])
            for c, m in zip(chunks, means):
                if m is None:
                    print(f"  chunk {c[0]} ({'front' if view == 1 else 'side'}): no usable ref, not aligned")
                    continue
                dx, dz = m[0] - gx, m[1] - gz
                print(f"  chunk {c[0]} ({'front' if view == 1 else 'side'}) shifted by "
                      f"({-dx:+.2f}, {-dz:+.2f}) mm to align its reference point")
                for r in c[view]:
                    r["x_mm"] -= dx
                    r["z_mm"] -= dz

    out = []
    dzs = []
    for ci, fr, sd in chunks:
        sd_by = {r["seq"]: r for r in sd}
        n_f = sum(r["ok"] for r in fr)
        n_s = sum(r["ok"] for r in sd)
        n_m = 0
        n_dz = 0
        for f in fr:
            s = sd_by.get(f["seq"])
            if s is None:
                continue
            if (f["a1"], f["a2"], f["a3"]) != (s["a1"], s["a2"], s["a3"]):
                sys.exit(f"Chunk {ci}, point {f['seq']}: the front and side files have different "
                         f"commands - are they from the same chunk?")
            if not (f["ok"] and s["ok"]):
                continue
            dz = f["z_mm"] - s["z_mm"]
            if abs(dz) > a.max_dz:
                n_dz += 1
                continue
            dzs.append(dz)
            n_m += 1
            out.append(dict(chunk=ci, seq=f["seq"], label=f["label"],
                            a1=int(f["a1"]), a2=int(f["a2"]), a3=int(f["a3"]),
                            X=round(f["x_mm"], 2), Y=round(sign * s["x_mm"], 2),
                            Z=round((f["z_mm"] + s["z_mm"]) / 2, 2),
                            z_front=round(f["z_mm"], 2), z_side=round(s["z_mm"], 2),
                            dz=round(dz, 2)))
        print(f"  chunk {ci}: usable front {n_f}, side {n_s} -> merged {n_m} "
              f"(dropped {n_dz} where front/side z differed by > {a.max_dz} mm)")

    if not out:
        sys.exit("No points could be merged.")
    with open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)

    dzs = np.array(dzs)
    print(f"\nWrote {a.out}: {len(out)} points "
          f"({sum(r['label'] == 'test' for r in out)} test, {sum(r['label'] == 'ref' for r in out)} ref).")
    print(f"  Front vs side z: mean {dzs.mean():+.2f} mm, std {dzs.std():.2f} mm, "
          f"max {np.abs(dzs).max():.2f} mm (the smaller, the better the two views agree)")
    refs = [r for r in out if r["label"] == "ref"]
    if len(refs) >= 2:
        for k in ("X", "Y", "Z"):
            v = np.array([r[k] for r in refs])
            print(f"  Reference point repeatability {k}: {v.mean():.1f} +/- {v.std():.2f} mm (n={len(v)})")


if __name__ == "__main__":
    main()
