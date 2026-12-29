"""random_chunk.py - write a chunk of random points for run_chunk.py.

Usage: python random_chunk.py                           (10 points, each servo 10 to 30 deg)
       python random_chunk.py --points 20 --max 60
       python random_chunk.py --chunks 3 --seed 5       (the same seed gives the same points)

Writes random1.csv, random2.csv, ... in the current folder. It takes the next free number, so
it never replaces an earlier chunk or its log.

run_chunk.py reaches every point in 1 s, so a larger --max also means a faster move.
These chunks have no reference points. For recordings that need them, use make_chunks.py.
Output columns: seq,label,a1,a2,a3   (label: test, or grid with --label grid)
fit_models.py trains on grid points and only checks itself on test points.
"""
import argparse
import csv
import os
import random
import sys

ANGLE_LIMIT = 135  # same as ANGLE_LIMIT in the firmware
SECONDS_PER_POINT = 7  # run_chunk.py: 1 s move, 3 s hold, 2 s home, 1 s wait


def next_name():
    n = 1
    while os.path.exists(f"random{n}.csv") or os.path.exists(f"random{n}_log.csv"):
        n += 1
    return f"random{n}.csv"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--points", type=int, default=10, help="points per chunk (default 10)")
    ap.add_argument("--min", type=int, default=10, help="smallest angle in degrees (default 10)")
    ap.add_argument("--max", type=int, default=30, help="largest angle in degrees (default 30)")
    ap.add_argument("--chunks", type=int, default=1, help="number of files (default 1)")
    ap.add_argument("--seed", type=int, help="repeat an earlier chunk (default: new points)")
    ap.add_argument("--label", choices=["test", "grid"], default="test")
    a = ap.parse_args()
    if not 0 <= a.min <= a.max <= ANGLE_LIMIT:
        sys.exit(f"Need 0 <= --min <= --max <= {ANGLE_LIMIT} degrees.")
    if a.points < 1 or a.chunks < 1:
        sys.exit("Need --points and --chunks of at least 1.")
    side = a.max - a.min + 1
    if a.points * a.chunks > side ** 3:
        sys.exit(f"Only {side ** 3} different points fit between --min and --max.")

    seed = random.randrange(10000) if a.seed is None else a.seed
    rng = random.Random(seed)
    used = set()
    for _ in range(a.chunks):
        rows = []
        while len(rows) < a.points:
            p = tuple(rng.randint(a.min, a.max) for _ in range(3))
            if p not in used:
                used.add(p)
                rows.append(p)
        name = next_name()
        with open(name, "x", newline="") as f:
            w = csv.writer(f)
            w.writerow(["seq", "label", "a1", "a2", "a3"])
            w.writerows((i, a.label, *p) for i, p in enumerate(rows, 1))
        print(f"Wrote {name}: {a.points} points from {a.min} to {a.max} deg, "
              f"about {a.points * SECONDS_PER_POINT} s to run")
    print(f"Seed {seed}. To get the same points again, add --seed {seed} to the same options.")


if __name__ == "__main__":
    main()
