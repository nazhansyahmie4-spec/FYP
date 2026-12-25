"""make_chunks.py - write the command files that run_chunk.py plays.

Usage: python make_chunks.py                      (writes chunk1.csv, chunk2.csv, chunk3.csv)
       python make_chunks.py --chunks 5 --tests 30 --out-dir commands

Every combination of the grid angles plus some random test points, shuffled and split evenly
between the chunks. Each chunk also gets the same reference point at its start, end and evenly
in between; tip_analysis.py --anchor-refs needs at least 3 of them, and merge_views.py uses
them to line the chunks up.

The default grid angles are the ones in data/dataset_3d.csv. The reference point is a new
choice, because the original one was not recorded.
Output columns: seq,label,a1,a2,a3   (label: grid | test | ref)
"""
import argparse
import csv
import itertools
import os
import random
import sys

ANGLE_LIMIT = 135  # same as ANGLE_LIMIT in the firmware


def make_chunks(a1, a2, a3, tests, refs, ref, chunks, seed):
    """Returns one list of (label, a1, a2, a3) per chunk."""
    rng = random.Random(seed)
    grid = list(itertools.product(a1, a2, a3))
    used = set(grid) | {tuple(ref)}
    points = [("grid", *p) for p in grid]
    spans = [range(min(a), max(a) + 1) for a in (a1, a2, a3)]
    free = len(spans[0]) * len(spans[1]) * len(spans[2]) - len(used)
    if tests > free:
        raise ValueError(f"Only {free} unused angle combinations are left for test points.")
    while tests > 0:
        p = tuple(rng.choice(s) for s in spans)
        if p not in used:
            used.add(p)
            points.append(("test", *p))
            tests -= 1
    rng.shuffle(points)

    out = []
    for c in range(chunks):
        rows = points[c::chunks]
        n = len(rows)
        # insert from the back so the earlier positions stay valid
        for k in reversed(range(refs)):
            rows.insert(round(k * n / (refs - 1)), ("ref", *ref))
        out.append(rows)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--a1", type=int, nargs="+", default=[20, 49, 78, 106, 135])
    ap.add_argument("--a2", type=int, nargs="+", default=[20, 49, 78, 106, 135])
    ap.add_argument("--a3", type=int, nargs="+", default=[47, 69, 91, 113, 135])
    ap.add_argument("--tests", type=int, default=16, help="random test points in total")
    ap.add_argument("--refs", type=int, default=3, help="reference points per chunk (at least 3)")
    ap.add_argument("--ref", type=int, nargs=3, default=[78, 78, 91], metavar=("A1", "A2", "A3"))
    ap.add_argument("--chunks", type=int, default=3)
    ap.add_argument("--seed", type=int, default=0, help="same seed = same files")
    ap.add_argument("--out-dir", default=".")
    a = ap.parse_args()
    if any(not 0 <= v <= ANGLE_LIMIT for v in a.a1 + a.a2 + a.a3 + a.ref):
        sys.exit(f"Angles must be between 0 and {ANGLE_LIMIT} degrees.")
    if a.refs < 3 or a.chunks < 1 or a.tests < 0:
        sys.exit("Need --refs of at least 3, --chunks of at least 1 and --tests of at least 0.")

    names = [os.path.join(a.out_dir, f"chunk{c + 1}.csv") for c in range(a.chunks)]
    existing = [n for n in names if os.path.exists(n)]
    if existing:
        sys.exit("Already there, not overwritten: " + ", ".join(existing))
    try:
        chunks = make_chunks(a.a1, a.a2, a.a3, a.tests, a.refs, a.ref, a.chunks, a.seed)
    except ValueError as e:
        sys.exit(str(e))
    os.makedirs(a.out_dir, exist_ok=True)
    for name, rows in zip(names, chunks):
        with open(name, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["seq", "label", "a1", "a2", "a3"])
            w.writerows((i, *r) for i, r in enumerate(rows, 1))
        print(f"Wrote {name}: {len(rows)} points, about {len(rows) * 7 / 60:.0f} min to run")


if __name__ == "__main__":
    main()
