"""repeat_return.py - repeatability and return-to-rest from one run filmed by both cameras.

Usage: python repeat_return.py c1f/front1 c1s/side1
Give the video names WITHOUT the extension, front first. It reads <name>_points.csv and
<name>_track.csv, which tip_analysis.py writes. Use the plain points files, not anchorfixed.

Repeatability, per target (n visits, all approached from home):
  l_i = 3D distance of visit i from the mean position of that target
  RP  = mean(l) + 3 * sd(l), with n-1 in the sd (the ISO 9283 definition)
Return: 3D distance from the rest position at set times after the HOME COMMAND. The firmware
takes the first 2 s to unwind the servos, so nothing before 2 s is recovery of the arm alone.
Rest is the position before the first move of the recording.
Writes <front name>_repeatability.csv and <front name>_return.csv.
"""
import csv
import sys

import numpy as np

AT = [2, 3, 5, 10, 20, 30, 45, 60]   # seconds after the home command
LEVELS = [5, 2, 1]                   # mm


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def load(stem):
    tr = read(stem + "_track.csv")
    num = lambda k: np.array([float(r[k]) if r[k] else np.nan for r in tr])
    return {int(r["seq"]): r for r in read(stem + "_points.csv")}, num("t_s"), num("x_mm"), num("z_mm")


def save(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("Wrote", path)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    (pf, tf, xf, zf), (ps, ts, xs, zs) = load(sys.argv[1]), load(sys.argv[2])
    seqs = sorted(set(pf) & set(ps))
    cmd = lambda r: (int(r["a1"]), int(r["a2"]), int(r["a3"]))
    if any(cmd(pf[s]) != cmd(ps[s]) for s in seqs):
        sys.exit("Front and side have different commands. Are they from the same run?")

    # ---- repeatability
    groups, skipped = {}, []
    for s in seqs:
        f, d = pf[s], ps[s]
        if int(f["ok"]) and int(d["ok"]):
            p = (float(f["x_mm"]), float(d["x_mm"]), (float(f["z_mm"]) + float(d["z_mm"])) / 2)
            groups.setdefault(cmd(f), []).append(p)
        else:
            skipped.append(s)
    if skipped:
        print("Not usable in both views, left out of repeatability: seq", skipped)
    out = []
    print("\nREPEATABILITY (mm)")
    for c, p in sorted(groups.items()):
        if len(p) < 2:
            continue
        p = np.array(p)
        m = p.mean(0)
        l = np.linalg.norm(p - m, axis=1)
        sd = p.std(0, ddof=1)
        rp = l.mean() + 3 * l.std(ddof=1)
        out.append(dict(a1=c[0], a2=c[1], a3=c[2], n=len(p), X=round(m[0], 2), Y=round(m[1], 2),
                        Z=round(m[2], 2), sd_X=round(sd[0], 2), sd_Y=round(sd[1], 2),
                        sd_Z=round(sd[2], 2), mean_l=round(l.mean(), 2), max_l=round(l.max(), 2),
                        first_to_last=round(float(np.linalg.norm(p[-1] - p[0])), 2), RP=round(rp, 2)))
        print(f"  {c}: n={len(p)}  mean distance {l.mean():.2f}  worst {l.max():.2f}  RP {rp:.2f}")
    if out:
        save(sys.argv[1] + "_repeatability.csv", out)

    # ---- return to rest
    def home_time(r):
        return float(r["t_video_s"]) + 0.8   # tip_analysis.py stores (end of hold - 0.8 s)

    def dist(s, tau):
        a, b = home_time(pf[s]) + tau, home_time(ps[s]) + tau
        g = lambda t, v, at: np.interp(at, t, v, left=np.nan, right=np.nan)
        return np.sqrt(g(tf, xf, a) ** 2 + g(ts, xs, b) ** 2
                       + ((g(tf, zf, a) + g(ts, zs, b)) / 2) ** 2)

    ends = [home_time(pf[b]) - home_time(pf[a]) - 4.4 for a, b in zip(seqs, seqs[1:]) if b == a + 1]
    if not ends:
        sys.exit("Need at least two points for the return curves.")
    wait = min(ends)   # home time free of the next move (1 s move + 3 s hold + margin)
    out = []
    for s in seqs:
        tau = np.arange(0, wait, 0.05)
        d = dist(s, tau)
        # median over 0.25 s so single noisy frames do not decide the result
        sm = np.array([np.nanmedian(d[max(0, i - 2):i + 3]) if np.isfinite(d[max(0, i - 2):i + 3]).any()
                       else np.nan for i in range(len(d))])
        row = dict(seq=s, **dict(zip(("a1", "a2", "a3"), cmd(pf[s]))), start_mm=round(float(sm[0]), 2))
        for a in AT:
            row[f"at_{a}s"] = round(float(np.interp(a, tau, sm)), 2) if a <= tau[-1] else ""
        for lv in LEVELS:   # time after which it STAYS inside the level
            above = np.where(~(sm <= lv))[0]
            k = above[-1] + 1 if len(above) else 0
            row[f"within_{lv}mm_s"] = round(float(tau[k]), 1) if k < len(tau) else "not reached"
        out.append(row)
    print(f"\nRETURN: distance from rest (mm), first {wait:.0f} s after each home command")
    keep = [k for k in out[0] if not (k.startswith("at_") and all(r[k] == "" for r in out))]
    out = [{k: r[k] for k in keep} for r in out]
    print("  " + "  ".join(keep))
    for r in out:
        print("  " + "  ".join(str(v).rjust(len(k)) for k, v in r.items()))
    save(sys.argv[1] + "_return.csv", out)


if __name__ == "__main__":
    main()
