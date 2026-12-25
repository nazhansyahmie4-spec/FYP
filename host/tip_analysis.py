"""tip_analysis.py - track the red tip in a recorded run and convert it to mm,
with stationary reference point tracking to cancel camera drift and sway.

STEP 1 (once per camera view, with the scale clip: ruler held in the arm's plane)
    python tip_analysis.py setup scale_clip.mp4 --ruler-mm 150 --view front
    -> Click both ends of the ruler, press Enter.
    -> Drag a box around the stationary reference point, press Enter.
    -> Drag a box around the tip travel area (keep red wires OUT), press Enter.
    -> Writes setup_front.json

STEP 2 (for every recorded run)
    python tip_analysis.py track E4_front_chunk1.mp4 chunk1_log.csv setup_front.json
    -> Writes <video>_points.csv, <video>_track.csv, and PNG graphs.
    (Optional: pass --ref-roi X Y W H if the stationary point changed location)
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HSV = dict(h_lo=8, h_hi=172, s_min=120, v_min=90)  # "red" in OpenCV HSV


# ---------------------------------------------------------------- setup ----
def grab_frame(path, t):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        sys.exit(f"Cannot open {path}")
    cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000)
    ok, f = cap.read()
    cap.release()
    if not ok:
        sys.exit("Could not read a frame from the video")
    return f


def ask_box(title, frame, tries=3, crosshair=True):
    """Let the user DRAW a rectangle (press, drag, release, Enter). Returns [x, y, w, h] or None."""
    h, w = frame.shape[:2]
    s = min(1.0, 950 / h, 1600 / w)
    view = cv2.resize(frame, None, fx=s, fy=s)
    for _ in range(tries):
        r = cv2.selectROI(title, view, showCrosshair=crosshair)
        cv2.destroyAllWindows()
        if r[2] > 0 and r[3] > 0:
            return [int(round(v / s)) for v in r]
        print("No box was drawn. Press and HOLD the mouse button, drag a rectangle, "
              "release, then press Enter (a single click is not enough).")
    return None


def cmd_setup(a):
    frame = grab_frame(a.video, a.time)
    h, w = frame.shape[:2]
    s = min(1.0, 950 / h, 1600 / w)
    view = cv2.resize(frame, None, fx=s, fy=s)

    # 1. Ruler distance
    if a.ruler_pts:
        x1, y1, x2, y2 = a.ruler_pts
    else:
        pts = []

        def on_mouse(ev, x, y, flags, param):
            if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < 2:
                pts.append((x / s, y / s))

        win = "Click both ends of the ruler, Enter = accept, r = redo"
        cv2.namedWindow(win)
        cv2.setMouseCallback(win, on_mouse)
        while True:
            img = view.copy()
            for p in pts:
                cv2.circle(img, (int(p[0] * s), int(p[1] * s)), 4, (0, 255, 0), -1)
            cv2.imshow(win, img)
            k = cv2.waitKey(30) & 0xFF
            if k == ord("r"):
                pts.clear()
            if k in (13, 10) and len(pts) == 2:
                break
            if k == 27:
                sys.exit("cancelled")
        cv2.destroyAllWindows()
        (x1, y1), (x2, y2) = pts

    ruler_px = math.hypot(x2 - x1, y2 - y1)
    tilt = math.degrees(math.atan2(abs(x2 - x1), abs(y2 - y1)))

    # 2. Stationary reference point (for sway/drift stabilization)
    if a.ref_roi:
        ref_roi = list(a.ref_roi)
    else:
        ref_roi = ask_box("Select the STATIONARY reference patch: DRAG a box, then Enter", frame)
        if ref_roi is None:
            print("WARNING: no reference box set - drift correction will not be available.")

    # 3. Tip ROI
    if a.roi:
        roi = list(a.roi)
    else:
        roi = ask_box("Drag a box where the tip can travel (no red wires). Enter = accept",
                      frame, crosshair=False)
    if not roi or roi[2] <= 0 or roi[3] <= 0:
        sys.exit("No tip region selected")

    setup = dict(
        view=a.view, width=w, height=h, ruler_mm=a.ruler_mm,
        ruler_px=ruler_px, px_per_mm=ruler_px / a.ruler_mm,
        roi=roi, ref_roi=ref_roi, hsv=HSV
    )
    out = f"setup_{a.view}.json"
    json.dump(setup, open(out, "w"), indent=2)
    print(f"Ruler: {ruler_px:.1f} px for {a.ruler_mm} mm -> {setup['px_per_mm']:.3f} px/mm")
    print(f"Ruler is {tilt:.1f} deg away from vertical.")
    print(f"Tip ROI: {roi}")
    print(f"Stationary Ref ROI: {ref_roi}\nSaved {out}")


# ---------------------------------------------------------------- drift ----
def refine_subpixel(res, max_loc):
    """Refine template match peak to sub-pixel accuracy using a quadratic fit."""
    x, y = max_loc
    h, w = res.shape
    dx, dy = 0.0, 0.0
    if 0 < x < w - 1:
        denom = res[y, x - 1] - 2 * res[y, x] + res[y, x + 1]
        if abs(denom) > 1e-5:
            dx = (res[y, x - 1] - res[y, x + 1]) / (2 * denom)
            dx = max(-0.5, min(0.5, dx))
    if 0 < y < h - 1:
        denom = res[y - 1, x] - 2 * res[y, x] + res[y + 1, x]
        if abs(denom) > 1e-5:
            dy = (res[y - 1, x] - res[y + 1, x]) / (2 * denom)
            dy = max(-0.5, min(0.5, dy))
    return x + dx, y + dy


class ReferenceTracker:
    """Tracks a stationary patch across frames to measure camera sway and drift."""

    def __init__(self, first_frame, ref_roi, search_margin=25):
        rx, ry, rw, rh = ref_roi
        self.template = cv2.cvtColor(first_frame[ry:ry + rh, rx:rx + rw], cv2.COLOR_BGR2GRAY)
        self.w = rw
        self.h = rh
        self.last_cx = rx + rw / 2.0
        self.last_cy = ry + rh / 2.0
        self.init_cx = self.last_cx
        self.init_cy = self.last_cy
        self.margin = search_margin
        self.frame_h, self.frame_w = first_frame.shape[:2]
        self.contrast = float(self.template.std())
        self.lost = 0
        self.n = 0

    def update(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        sx1 = max(0, int(round(self.last_cx - self.w / 2.0 - self.margin)))
        sy1 = max(0, int(round(self.last_cy - self.h / 2.0 - self.margin)))
        sx2 = min(self.frame_w, int(round(self.last_cx + self.w / 2.0 + self.margin)))
        sy2 = min(self.frame_h, int(round(self.last_cy + self.h / 2.0 + self.margin)))

        search_area = gray[sy1:sy2, sx1:sx2]
        if search_area.shape[0] < self.h or search_area.shape[1] < self.w:
            return 0.0, 0.0

        self.n += 1
        res = cv2.matchTemplate(search_area, self.template, cv2.TM_CCOEFF_NORMED)
        _, max_val, _, max_loc = cv2.minMaxLoc(res)

        if max_val < 0.5:  # occlusion or extreme motion blur
            self.lost += 1
            dx = self.last_cx - self.init_cx
            dy = self.last_cy - self.init_cy
            return dx, dy

        sub_x, sub_y = refine_subpixel(res, max_loc)
        self.last_cx = sx1 + sub_x + self.w / 2.0
        self.last_cy = sy1 + sub_y + self.h / 2.0

        dx = self.last_cx - self.init_cx
        dy = self.last_cy - self.init_cy
        return dx, dy


# ---------------------------------------------------------------- track ----
def show_progress(i, total, elapsed):
    """one-line progress bar: frame i of total, speed and time left"""
    fps = i / elapsed if elapsed > 0 else 0.0
    if total:
        frac = min(1.0, i / total)
        n = int(30 * frac)
        eta = (total - i) / fps if fps > 0 else 0
        msg = (f"\r[{'#' * n}{'-' * (30 - n)}] frame {i}/{total} ({100 * frac:.1f}%) "
               f"{fps:.0f} fps ETA {int(eta // 60)}:{int(eta % 60):02d} ")
    else:
        msg = f"\rframe {i} {fps:.0f} fps"
    sys.stdout.write(msg)
    sys.stdout.flush()


def red_mask(frame, roi, hsv):
    """0/1 mask of 'red' pixels inside roi (size of the roi)"""
    x, y, w, h = roi
    hs = cv2.cvtColor(frame[y:y + h, x:x + w], cv2.COLOR_BGR2HSV)
    m = (((hs[..., 0] <= hsv["h_lo"]) | (hs[..., 0] >= hsv["h_hi"]))
         & (hs[..., 1] >= hsv["s_min"]) & (hs[..., 2] >= hsv["v_min"])).astype(np.uint8)
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def red_blobs(frame, roi, hsv, min_area):
    """all red blobs inside roi as (cx, cy, area) in full-frame pixel coordinates"""
    x, y, w, h = roi
    m = red_mask(frame, roi, hsv)
    n, _, st, cen = cv2.connectedComponentsWithStats(m)
    return [(cen[k][0] + x, cen[k][1] + y, int(st[k, cv2.CC_STAT_AREA]))
            for k in range(1, n) if st[k, cv2.CC_STAT_AREA] >= min_area]


class TipTracker:
    """Follows ONE red blob frame to frame so a red wire or reflection can't steal the lock."""

    def __init__(self, ppm, max_jump_mm=40.0):
        self.max_jump = max_jump_mm * ppm  # px the tip may move between frames
        self.last = None
        self.area = None        # running tip size
        self.ref_area = None    # tip size at the first lock (never changes)
        self.cur_area = float("nan")
        self.miss = 0

    def pick(self, blobs):
        if self.miss > 90:  # lost for ~3 s: forget the position, keep the tip size
            self.last = None
            self.cur_area = float("nan")
        if not blobs:
            self.miss += 1
            return None
        if self.last is None:
            if self.area is None:  # very first lock: biggest blob
                b = max(blobs, key=lambda b: b[2])
            else:  # re-lock after a long loss: blob closest to the tip's size
                ok = [b for b in blobs if 0.4 * self.ref_area <= b[2] <= 2.5 * self.ref_area]
                if not ok:
                    self.miss += 1
                    return None
                b = min(ok, key=lambda b: abs(math.log(b[2] / self.ref_area)))
        else:
            allowed = self.max_jump * min(3.0, 1 + 0.2 * self.miss)  # widen a little while lost
            ok = [b for b in blobs
                  if math.hypot(b[0] - self.last[0], b[1] - self.last[1]) <= allowed
                  and 0.4 * self.ref_area <= b[2] <= 2.5 * self.ref_area]  # tiny red dots never count
            if not ok:
                self.miss += 1
                return None
            b = min(ok, key=lambda b: math.hypot(b[0] - self.last[0], b[1] - self.last[1]))
        if self.ref_area is None:
            self.ref_area = float(b[2])
        self.area = b[2] if self.area is None else 0.9 * self.area + 0.1 * b[2]
        self.cur_area = float(b[2])
        self.last = (b[0], b[1])
        self.miss = 0
        return b[0], b[1]


def track_video(path, setup, min_area, ref_roi_override=None, lock_png=None):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        sys.exit(f"Cannot open {path}")
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if (w, h) != (setup["width"], setup["height"]):
        print(f"WARNING: video is {w}x{h} but setup was {setup['width']}x{setup['height']}.")

    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    ref_roi = ref_roi_override or setup.get("ref_roi")
    ref_tracker = None
    tip = TipTracker(setup["px_per_mm"])

    T, X, Y, AR = [], [], [], []
    DriftX, DriftY = [], []
    i = 0
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 0
    t_start = time.time()
    last_print = 0.0

    base_rx, base_ry, base_rw, base_rh = setup["roi"]

    while True:
        ok, f = cap.read()
        if not ok:
            break
        t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        if t == 0 and i > 0:
            t = i / fps

        # 1. Track stationary point to determine camera sway
        if ref_roi is not None:
            if ref_tracker is None:
                # search_margin=50 ensures it won't lose lock during sudden jerks/steps
                ref_tracker = ReferenceTracker(f, ref_roi, search_margin=50)
            dx, dy = ref_tracker.update(f)
        else:
            dx, dy = 0.0, 0.0

        # 2. DYNAMICALLY SHIFT TIP ROI: move the tip box with the camera
        cur_rx = int(round(base_rx + dx))
        cur_ry = int(round(base_ry + dy))

        # Clamp to image frame boundaries so 7cm drift doesn't crash OpenCV
        x1 = max(0, min(w - 1, cur_rx))
        y1 = max(0, min(h - 1, cur_ry))
        x2 = max(x1 + 1, min(w, cur_rx + base_rw))
        y2 = max(y1 + 1, min(h, cur_ry + base_rh))
        shifted_roi = [x1, y1, x2 - x1, y2 - y1]

        # 3. Track red tip inside the shifted ROI
        blobs = red_blobs(f, shifted_roi, setup["hsv"], min_area)
        p = tip.pick(blobs)
        if i == 0:
            print()
            if p is None:
                print("WARNING: no red tip found in the first frame - check the tip box and colour.")
            else:
                print(f"Tip locked at ({p[0]:.0f}, {p[1]:.0f}) px, area {tip.area:.0f} px.")
            if len(blobs) > 1:
                print(f"WARNING: {len(blobs)} red objects inside the tip box in the first frame: "
                      + ", ".join(f"({b[0]:.0f},{b[1]:.0f}; area {b[2]})" for b in blobs)
                      + "\n  Shrink the tip box so it holds only the tip (red wires?).")
            if lock_png:
                vis = f.copy()
                cv2.rectangle(vis, (shifted_roi[0], shifted_roi[1]),
                              (shifted_roi[0] + shifted_roi[2], shifted_roi[1] + shifted_roi[3]),
                              (0, 255, 0), 3)
                if ref_roi is not None:
                    rx_, ry_, rw_, rh_ = ref_roi
                    cv2.rectangle(vis, (rx_, ry_), (rx_ + rw_, ry_ + rh_), (255, 128, 0), 3)
                if p is not None:
                    cv2.circle(vis, (int(p[0]), int(p[1])), 25, (0, 255, 255), 3)
                sc = min(1.0, 1000 / vis.shape[0])
                cv2.imwrite(lock_png, cv2.resize(vis, None, fx=sc, fy=sc))

        T.append(t)
        # Convert detected tip back to stabilized origin
        X.append((p[0] - dx) if p else np.nan)
        Y.append((p[1] - dy) if p else np.nan)
        AR.append(tip.cur_area)
        DriftX.append(dx)
        DriftY.append(dy)
        i += 1
        now_ = time.time()
        if now_ - last_print > 0.25:
            last_print = now_
            show_progress(i, total, now_ - t_start)

    cap.release()
    show_progress(i, i, time.time() - t_start)
    print()
    ref_info = None
    if ref_tracker is not None:
        ref_info = dict(contrast=ref_tracker.contrast,
                        lost_pct=100.0 * ref_tracker.lost / max(1, ref_tracker.n))
    return (np.array(T), np.array(X), np.array(Y), np.array(DriftX), np.array(DriftY),
            np.array(AR), ref_info)


def wmed(t, v, lo, hi):
    s = (t >= lo) & (t <= hi) & np.isfinite(v)
    if not s.any():
        return np.nan, np.nan, 0, np.nan
    return float(np.median(v[s])), float(np.std(v[s])), int(s.sum()), float(np.ptp(v[s]))


def anchor_fix(rows):
    """Remove slow camera drift using the repeated 'ref' command as anchors.
    Fits a straight line through the ref positions over time and subtracts it."""
    refs = [r for r in rows if r["label"] == "ref" and r.get("ok", 1)
            and np.isfinite(r["x_mm"]) and np.isfinite(r["z_mm"])]
    if len(refs) < 3:
        print(f"Anchor correction skipped: needs at least 3 good 'ref' points (found {len(refs)}).")
        return None
    ts = np.array([r["t_video_s"] for r in refs])
    out = {}
    for key in ("x_mm", "z_mm"):
        v = np.array([r[key] for r in refs])
        c = np.polyfit(ts, v, 1)
        out[key] = c
        res_before, res_after = v.std(), (v - np.polyval(c, ts)).std()
        print(f"  {key}: ref scatter {res_before:.2f} -> {res_after:.2f} mm, "
              f"drift {c[0] * 60:+.2f} mm/min")
    t0 = ts[0]
    fixed = []
    for r in rows:
        r2 = dict(r)
        if not np.isfinite(r["x_mm"]):
            fixed.append(r2)
            continue
        for key in ("x_mm", "z_mm"):
            r2[key] = round(r[key] - (np.polyval(out[key], r["t_video_s"])
                                      - np.polyval(out[key], t0)), 2)
        r2["disp_mm"] = round(math.hypot(r2["x_mm"], r2["z_mm"]), 2)
        fixed.append(r2)
    return fixed


def apply_hsv_overrides(setup, a):
    if getattr(a, "s_min", None) is not None:
        setup["hsv"]["s_min"] = a.s_min
    if getattr(a, "v_min", None) is not None:
        setup["hsv"]["v_min"] = a.v_min


def cmd_track(a):
    setup = json.load(open(a.setup))
    apply_hsv_overrides(setup, a)
    ppm = setup["px_per_mm"]
    rows = list(csv.DictReader(open(a.log)))
    for r in rows:
        for k in ("a1", "a2", "a3", "t_move_start", "t_hold_start", "t_hold_end", "t_home_end"):
            r[k] = float(r[k])
    stem = a.out or os.path.splitext(a.video)[0]

    if a.pick_ref:
        box = ask_box("Drag a box around the STATIONARY reference patch "
                      "(a corner or edge with texture). Enter = accept", grab_frame(a.video, 0.0))
        if box:
            a.ref_roi = box
            print("Reference ROI for this video:", box,
                  "(reuse it with --ref-roi " + " ".join(map(str, box)) + ")")
    if not (a.ref_roi or setup.get("ref_roi")) and not a.no_ref:
        sys.exit("No stationary reference box is set, so camera drift would NOT be corrected.\n"
                 "Run again with --pick-ref (DRAG a rectangle with the mouse; a single click is "
                 "not enough),\nor add --no-ref to run without drift correction.")

    print("Tracking the red tip & stabilizing camera drift...")
    t, x, y, dx_px, dy_px, area, ref_info = track_video(a.video, setup, a.min_area, a.ref_roi,
                                                        lock_png=stem + "_lock.png")
    print(f"Check {stem}_lock.png: green = tip search box, orange = reference patch, "
          f"yellow circle = tip.")
    fin = np.isfinite(x)
    print(f"{len(t)} frames, tip found in {100 * fin.mean():.1f}% of them")
    if fin.mean() < 0.9:
        print("WARNING: tip lost in many frames - check ROI / lighting / red threshold.")
    if ref_info:
        max_drift_mm = np.max(np.hypot(dx_px, dy_px)) / ppm
        rate_x = np.polyfit(t, dx_px / ppm, 1)[0] * 60
        rate_z = np.polyfit(t, -dy_px / ppm, 1)[0] * 60
        print(f"Camera drift compensation active: max sway corrected = {max_drift_mm:.2f} mm; "
              f"average drift rate x {rate_x:+.2f}, z {rate_z:+.2f} mm/min")
        print(f"Reference patch: texture {ref_info['contrast']:.0f}, "
              f"lost in {ref_info['lost_pct']:.1f}% of frames")
        if ref_info["contrast"] < 10:
            print("WARNING: the reference patch has little texture - pick a corner/edge instead.")
        if ref_info["lost_pct"] > 5:
            print("WARNING: reference lost in many frames - is it really stationary and unobstructed?")
    else:
        print("No reference point set: camera drift is NOT compensated.")

    # Rest position and motion onset
    m0 = t < 2.0
    x0, y0 = np.nanmedian(x[m0]), np.nanmedian(y[m0])
    d0 = np.hypot(x - x0, y - y0) / ppm
    moved = np.where((d0 > 2.0) & (t > 0.5) & np.isfinite(d0))[0]
    if len(moved) == 0:
        sys.exit("The tip never moved more than 2 mm - wrong video or ROI?")
    onset = float(t[moved[0]])
    rest = (t >= max(0.0, onset - 2.0)) & (t <= onset - 0.3) & fin
    x0, y0 = float(np.median(x[rest])), float(np.median(y[rest]))
    if onset < 2.5:
        print("WARNING: motion starts within 2.5 s of the video start - rest position may be poor.")
    off = onset - a.latency - rows[0]["t_move_start"]
    print(f"Rest position (px): {x0:.1f}, {y0:.1f}. First motion at {onset:.2f} s in the video "
          f"-> log time 0 is video time {off:.2f} s (latency assumed {a.latency} s).")

    mm = lambda xp, yp: ((xp - x0) / ppm, -(yp - y0) / ppm)  # right, up
    xm, zm = mm(x, y)
    disp = np.hypot(xm, zm)

    a_typ = float(np.nanmedian(area))  # typical tip size over the whole video
    out_rows = []
    for i, r in enumerate(rows):
        he = r["t_hold_end"] + off
        hx, sx, n, rx = wmed(t, x, he - 1.5, he - 0.1)
        hy, sy, _, ry = wmed(t, y, he - 1.5, he - 0.1)
        px_, pz_ = mm(hx, hy)
        if i + 1 < len(rows):
            nxt = rows[i + 1]["t_move_start"] + off
            rlo, rhi = nxt - 0.6, nxt - 0.1
        else:
            rlo, rhi = t[-1] - 1.2, t[-1] - 0.2
        qx = wmed(t, x, rlo, rhi)[0]
        qy = wmed(t, y, rlo, rhi)[0]
        sx_, sz_ = mm(qx, qy)
        rng = max(rx, ry) / ppm if n else float("nan")
        ar = wmed(t, area, he - 1.5, he - 0.1)[0] / a_typ if n else float("nan")
        out_rows.append(dict(
            seq=r["seq"], label=r["label"], a1=int(r["a1"]), a2=int(r["a2"]), a3=int(r["a3"]),
            x_mm=round(px_, 2), z_mm=round(pz_, 2), disp_mm=round(math.hypot(px_, pz_), 2),
            std_px=round(max(sx, sy), 2), range_mm=round(rng, 2),
            settled=int(rng < a.max_range) if n else 0, frames=n,
            area_ratio=round(ar, 2),
            ok=int(n >= 20 and rng < a.max_range and ar >= 0.6),
            end_of_home_x_mm=round(sx_, 2), end_of_home_z_mm=round(sz_, 2),
            end_of_home_resid_mm=round(math.hypot(sx_, sz_), 2),
            t_video_s=round(he - 0.8, 2)))

    with open(stem + "_points.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out_rows[0].keys()))
        w.writeheader()
        w.writerows(out_rows)
    if a.anchor_refs:
        print("Anchor drift correction using the repeated reference point:")
        fixed = anchor_fix(out_rows)
        if fixed:
            with open(stem + "_points_anchorfixed.csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(fixed[0].keys()))
                w.writeheader()
                w.writerows(fixed)
            print(f"  wrote {stem}_points_anchorfixed.csv (use this file instead of _points.csv)")
    with open(stem + "_track.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x_mm", "z_mm", "disp_mm", "cam_drift_x_mm", "cam_drift_z_mm"])
        for k in range(len(t)):
            drift_x_mm = round(dx_px[k] / ppm, 3)
            drift_z_mm = round(-dy_px[k] / ppm, 3)
            w.writerow([round(t[k], 3)] + [
                ("" if not np.isfinite(v) else round(v, 3)) for v in (xm[k], zm[k], disp[k])
            ] + [drift_x_mm, drift_z_mm])

    # ------------------------------------------------------------ graphs ---
    fig, ax = plt.subplots(3, 1, figsize=(13, 8), sharex=True)
    for a_, v, name in ((ax[0], xm, "x (mm, right +)"), (ax[1], zm, "z (mm, up +)")):
        a_.plot(t, v, lw=0.8, color="k")
        for r in rows:
            a_.axvspan(r["t_hold_start"] + off, r["t_hold_end"] + off, color="g", alpha=0.10)
            he = r["t_hold_end"] + off
            a_.axvspan(he - 1.5, he - 0.1, color="g", alpha=0.35)
            a_.axvline(r["t_move_start"] + off, color="b", lw=0.5, ls=":")
        a_.set_ylabel(name)
        a_.grid(alpha=0.3)

    # Plot measured camera drift
    ax[2].plot(t, dx_px / ppm, label="Camera sway X (mm)", color="tab:blue", lw=0.8)
    ax[2].plot(t, -dy_px / ppm, label="Camera sway Z (mm)", color="tab:orange", lw=0.8)
    ax[2].set_ylabel("Drift (mm)")
    ax[2].set_xlabel("video time (s)")
    ax[2].legend(loc="upper right")
    ax[2].grid(alpha=0.3)
    ax[0].set_title("Drift-corrected tip position vs time. Dark green = frames used for each point, "
                    "light green = hold, dotted = move start. Dark green must sit on flat parts.")
    fig.tight_layout()
    fig.savefig(stem + "_timeline.png", dpi=130)

    fig, ax = plt.subplots(figsize=(6, 7))
    col = {"ref": "r", "grid": "tab:blue", "test": "tab:green"}
    for r in out_rows:
        ax.scatter(r["x_mm"], r["z_mm"], c=col.get(r["label"], "k"), s=25)
        ax.annotate(r["seq"], (r["x_mm"], r["z_mm"]), fontsize=7, xytext=(3, 3),
                    textcoords="offset points")
    ax.scatter([0], [0], marker="x", c="k", s=60, label="rest")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("z (mm, up +)")
    ax.set_title("Tip at each point (red = ref, blue = grid, green = test)")
    fig.tight_layout()
    fig.savefig(stem + "_xz.png", dpi=130)

    hs = rows[-1]["t_hold_end"] + off
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    sel = t >= hs
    ax[0].plot(t[sel] - hs, disp[sel], "k")
    for lv in (0.5, 1, 2):
        ax[0].axhline(lv, color="gray", ls=":", lw=0.8)
    ax[0].set_xlabel("seconds since last home command")
    ax[0].set_ylabel("distance from rest (mm)")
    ax[0].set_title("Return curve after the last point")
    ax[0].grid(alpha=0.3)
    ax[1].bar([r["seq"] for r in out_rows], [r["end_of_home_resid_mm"] for r in out_rows])
    ax[1].set_xlabel("point")
    ax[1].set_ylabel("distance from rest at end of home wait (mm)")
    ax[1].set_title("Did the arm get back before the next move?")
    fig.tight_layout()
    fig.savefig(stem + "_return.png", dpi=130)

    print(f"\nPoints: {len(out_rows)}, usable (tip seen >= 20 frames and settled): "
          f"{sum(r['ok'] for r in out_rows)}")
    bad = [str(r["seq"]) for r in out_rows if not r["ok"]]
    if bad:
        print("Points NOT usable (tip dark/lost or not settled), seq: " + ", ".join(bad))
    resid = [r["end_of_home_resid_mm"] for r in out_rows[:-1]
             if np.isfinite(r["end_of_home_resid_mm"])]
    if resid:
        print(f"Return residual before next move: mean {np.mean(resid):.1f} mm, "
              f"max {np.max(resid):.1f} mm")
    refs = [r for r in out_rows if r["label"] == "ref"]
    if len(refs) >= 2:
        rx = np.array([r["x_mm"] for r in refs])
        rz = np.array([r["z_mm"] for r in refs])
        print(f"Reference point repeatability (n={len(refs)}): "
              f"x {rx.mean():.1f} +/- {rx.std():.2f} mm, z {rz.mean():.1f} +/- {rz.std():.2f} mm")
    after = t >= hs
    if after.sum() > 5 and t[-1] - hs > 8:
        print("Time after last home command to get within a distance of rest:")
        for lv in (2.0, 1.0, 0.5):
            hit = np.where(after & (disp <= lv))[0]
            print(f"  within {lv} mm: " + (f"{t[hit[0]] - hs:.1f} s" if len(hit) else
                                           f"not reached in {t[-1] - hs:.1f} s of video"))
    print(f"\nWrote {stem}_points.csv, {stem}_track.csv, {stem}_timeline.png, "
          f"{stem}_xz.png, {stem}_return.png")


def cmd_check(a):
    """Quick look at single frames: what does the red detector see at these times?"""
    setup = json.load(open(a.setup))
    apply_hsv_overrides(setup, a)
    hsv = setup["hsv"]
    print(f"Red thresholds: saturation >= {hsv['s_min']}, brightness >= {hsv['v_min']}")
    stem = a.out or os.path.splitext(a.video)[0]
    for tt in a.times:
        f = grab_frame(a.video, tt)
        blobs = red_blobs(f, setup["roi"], hsv, a.min_area)
        x, y, w, h = setup["roi"]
        vis = f.copy()
        cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 0), 2)
        for b in blobs:
            cv2.circle(vis, (int(b[0]), int(b[1])), 22, (0, 255, 255), 3)
            cv2.putText(vis, str(b[2]), (int(b[0]) + 26, int(b[1])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        mask = np.zeros(f.shape[:2], np.uint8)
        mask[y:y + h, x:x + w] = red_mask(f, setup["roi"], hsv) * 255
        panel = np.hstack([vis, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)])
        sc = min(1.0, 900 / panel.shape[0], 2000 / panel.shape[1])
        out = f"{stem}_check_{tt:g}s.png"
        cv2.imwrite(out, cv2.resize(panel, None, fx=sc, fy=sc))
        print(f"  t={tt:g}s: {len(blobs)} red blob(s) "
              + ", ".join(f"({b[0]:.0f},{b[1]:.0f}; area {b[2]})" for b in blobs) + f" -> {out}")


# ----------------------------------------------------------------- main ----
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("setup")
    s.add_argument("video")
    s.add_argument("--ruler-mm", type=float, default=150.0)
    s.add_argument("--view", default="front")
    s.add_argument("--time", type=float, default=2.0, help="frame time (s) to use")
    s.add_argument("--ruler-pts", type=float, nargs=4, metavar=("X1", "Y1", "X2", "Y2"))
    s.add_argument("--roi", type=int, nargs=4, metavar=("X", "Y", "W", "H"),
                   help="ROI for red tip tracking")
    s.add_argument("--ref-roi", type=int, nargs=4, metavar=("X", "Y", "W", "H"),
                   help="ROI for stationary reference point")

    t = sub.add_parser("track")
    t.add_argument("video")
    t.add_argument("log")
    t.add_argument("setup")
    t.add_argument("--latency", type=float, default=0.3,
                   help="s between the first move command and visible tip motion")
    t.add_argument("--min-area", type=int, default=30)
    t.add_argument("--ref-roi", type=int, nargs=4, metavar=("X", "Y", "W", "H"),
                   help="override stationary reference ROI directly from this video")
    t.add_argument("--s-min", type=int, help="min colour saturation counted as red (default from setup, 120)")
    t.add_argument("--v-min", type=int,
                   help="min brightness counted as red (default from setup, 90); lower it if the tip goes dark")
    t.add_argument("--anchor-refs", action="store_true",
                   help="also remove slow drift using the repeated ref points (needs >= 3 refs)")
    t.add_argument("--max-range", type=float, default=2.0,
                   help="a point counts as settled if the tip moves less than this (mm) during the window")
    t.add_argument("--no-ref", action="store_true",
                   help="run without drift correction (otherwise a reference box is required)")
    t.add_argument("--pick-ref", action="store_true",
                   help="draw the stationary reference box on THIS video's first frame")
    t.add_argument("--out", default=None, help="output file prefix")

    c = sub.add_parser("check", help="save annotated frames at given times to test the red detection")
    c.add_argument("video")
    c.add_argument("setup")
    c.add_argument("--times", type=float, nargs="+", required=True, help="video times in seconds")
    c.add_argument("--s-min", type=int)
    c.add_argument("--v-min", type=int)
    c.add_argument("--min-area", type=int, default=30)
    c.add_argument("--out", default=None)

    args = ap.parse_args()
    {"setup": cmd_setup, "track": cmd_track, "check": cmd_check}[args.cmd](args)
